`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_raster
 * @brief Rasterizador de um SM: busca de triângulos, setup, varredura hierárquica
 *        e interpolação de baricêntricas e Z.
 *
 *   BUSCA     percorre a lista do tile com até 4 leituras de triângulo em voo.
 *   SETUP     equações de aresta exatas (24.8, regra top-left) em 7 ciclos com 4
 *             multiplicadores 25x25, em paralelo com a varredura do anterior.
 *   VARREDURA linhas de 4 blocos 8x8 (2 ciclos) com rejeição trivial; dentro de um
 *             bloco, faixas de 8x2 pixels por ciclo. Regiões vazias custam no
 *             máximo 1 ciclo por faixa.
 *   INTERP    2 pixels por ciclo: l1, l2 = E/área e z = z0 + l1*dz1 + l2*dz2 (FP32,
 *             FMA em pipeline). Um quad a cada 2 ciclos.
 *
 *  Contrato: |x|,|y| < 32768 pixels (o setup em software recorta na guard band);
 *  um triângulo fora da faixa é descartado.
 */
module krypton_raster
    import krypton_pkg::*;
    import krypton_fp_pkg::*;
#(
    parameter int TILE = 32
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  gfx_cfg_t            cfg,

    // tile a rasterizar
    input  wire                 start,
    input  wire                 s_buf,
    input  wire  [15:0]         s_tx, s_ty,
    input  wire  [15:0]         s_cnt,
    input  wire  [31:0]         s_chunk,         // endereço do primeiro chunk da lista
    output logic                busy,            // ainda há triângulos a varrer
    output logic                done,            // pulso: varredura do tile terminada

    // leitura de memória
    output logic                rd_valid,
    input  wire                 rd_ready,
    output logic [31:0]         rd_addr,
    output logic [2:0]          rd_slot,         // 0..3 triângulo, 4 chunk
    input  wire                 rsp_valid,
    input  wire  [2:0]          rsp_slot,
    input  wire  [511:0]        rsp_data,

    // quads interpolados
    output logic                q_valid,
    input  wire                 q_ready,
    output logic                q_buf,
    output logic [4:0]          q_x, q_y,        // coordenada do quad no tile (par)
    output logic [3:0]          q_cov,
    output logic [15:0]         q_state,
    output logic [31:0]         q_tri,
    output logic [3:0][31:0]    q_l1, q_l2, q_z,
    output logic [1:0]          q_emit           // por buffer: quad entrou no pipeline
);
    localparam int EW  = 52;
    localparam int CWD = 25;                     // diferença de coordenadas
    localparam int TSH = $clog2(TILE);
    typedef logic signed [EW-1:0]  ev_t;
    typedef logic signed [CWD-1:0] cv_t;

    // =====================================================================
    // Busca da lista e dos triângulos
    // =====================================================================
    typedef enum logic [2:0] { F_IDLE, F_CHUNK, F_CHUNKW, F_TRI, F_END } fst_t;
    fst_t         fs;
    logic [15:0]  f_left;                        // triângulos ainda não pedidos
    logic [3:0]   f_ci;                          // posição no chunk
    logic [31:0]  f_caddr;
    logic [511:0] f_chunk;
    logic         r_buf;
    logic [15:0]  r_tx, r_ty;
    logic [3:0]   tq_v, tq_rdy;                  // fila de triângulos
    logic [351:0] tq_d [4];
    logic [31:0]  tq_a [4];
    logic [1:0]   tq_hd, tq_tl;
    logic         tq_pop;

    wire [31:0] f_taddr = cfg.tri_base + (f_chunk[f_ci*32 +: 32] << 6);
    always_comb begin
        rd_valid = 1'b0; rd_addr = f_taddr; rd_slot = {1'b0, tq_tl};
        if (fs == F_CHUNK) begin rd_valid = 1'b1; rd_addr = f_caddr; rd_slot = 3'd4; end
        else if (fs == F_TRI && !tq_v[tq_tl]) rd_valid = 1'b1;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fs <= F_IDLE; tq_v <= '0; tq_rdy <= '0; tq_hd <= '0; tq_tl <= '0;
        end else begin
            case (fs)
                F_IDLE: if (start) begin
                    r_buf <= s_buf; r_tx <= s_tx; r_ty <= s_ty;
                    f_left <= s_cnt; f_caddr <= s_chunk; f_ci <= '0;
                    fs <= (s_cnt == 0) ? F_END : F_CHUNK;
                end
                F_CHUNK: if (rd_ready) fs <= F_CHUNKW;
                F_CHUNKW: if (rsp_valid && rsp_slot == 3'd4) begin
                    f_chunk <= rsp_data; f_ci <= '0; fs <= F_TRI;
                end
                F_TRI: if (rd_valid && rd_ready) begin
                    tq_v[tq_tl] <= 1'b1; tq_rdy[tq_tl] <= 1'b0; tq_a[tq_tl] <= f_taddr;
                    tq_tl <= tq_tl + 2'd1;
                    f_left <= f_left - 16'd1; f_ci <= f_ci + 4'd1;
                    if (f_left == 16'd1) fs <= F_END;
                    else if (f_ci == 4'd14) begin fs <= F_CHUNK; f_caddr <= f_chunk[15*32 +: 32]; end
                end
                F_END: if (done) fs <= F_IDLE;
                default: fs <= F_IDLE;
            endcase
            if (rsp_valid && !rsp_slot[2]) begin
                tq_rdy[rsp_slot[1:0]] <= 1'b1; tq_d[rsp_slot[1:0]] <= rsp_data[351:0];
            end
            if (tq_pop) begin tq_v[tq_hd] <= 1'b0; tq_rdy[tq_hd] <= 1'b0; tq_hd <= tq_hd + 2'd1; end
        end
    end

    // =====================================================================
    // Setup
    // =====================================================================
    localparam int NS = 8;                       // triângulos com quads no pipeline
    logic [NS-1:0] sl_v;
    logic [5:0]    sl_n   [NS];                  // meios quads em voo
    logic [NS-1:0] sl_open;                      // ainda sendo varrido
    logic [31:0]   sl_tri [NS], sl_inv [NS], sl_z0 [NS], sl_dz1 [NS], sl_dz2 [NS];
    logic [15:0]   sl_st  [NS];
    logic [2:0]    sl_nx;

    typedef enum logic [2:0] { U_IDLE, U_M1, U_M2, U_ADD, U_SUM, U_RDY } ust_t;
    ust_t          us;
    logic          tv_take;                      // a varredura aceitou o triângulo pronto
    wire  [351:0]  td = tq_d[tq_hd];
    logic signed [31:0] vx [3], vy [3];
    logic          t_skip, t_range;
    logic [4:0]    t_x0, t_x1, t_y0, t_y1;
    logic signed [23:0] t_ox, t_oy;              // centro do pixel (0,0) do tile
    always_comb begin
        logic signed [31:0] mnx, mxx, mny, mxy, ox, oy, wl, hl;
        t_range = 1'b0;
        for (int i = 0; i < 3; i++) begin
            vx[i] = td[(2*i)*32 +: 32]; vy[i] = td[(2*i+1)*32 +: 32];
            if (vx[i][31:23] != {9{vx[i][31]}} || vy[i][31:23] != {9{vy[i][31]}}) t_range = 1'b1;
        end
        mnx = vx[0]; mxx = vx[0]; mny = vy[0]; mxy = vy[0];
        for (int i = 1; i < 3; i++) begin
            if (vx[i] < mnx) mnx = vx[i];
            if (vx[i] > mxx) mxx = vx[i];
            if (vy[i] < mny) mny = vy[i];
            if (vy[i] > mxy) mxy = vy[i];
        end
        // retângulo envolvente em pixels, relativo ao tile
        ox = {16'b0, r_tx} << TSH; oy = {16'b0, r_ty} << TSH;
        mnx = (mnx >>> 8) - ox; mxx = (mxx >>> 8) - ox;
        mny = (mny >>> 8) - oy; mxy = (mxy >>> 8) - oy;
        wl = $signed({16'b0, cfg.width}) - 1 - ox; hl = $signed({16'b0, cfg.height}) - 1 - oy;
        if (wl > TILE - 1) wl = TILE - 1;
        if (hl > TILE - 1) hl = TILE - 1;
        if (mnx < 0) mnx = 0;
        if (mny < 0) mny = 0;
        if (mxx > wl) mxx = wl;
        if (mxy > hl) mxy = hl;
        t_skip = t_range || (mnx > mxx) || (mny > mxy) || td[10*32 + 16];
        t_x0 = mnx[4:0]; t_x1 = mxx[4:0]; t_y0 = mny[4:0]; t_y1 = mxy[4:0];
        t_ox = 24'((ox <<< 8) + 128); t_oy = 24'((oy <<< 8) + 128);
    end

    cv_t           u_A [3], u_B [3], u_dx [3], u_dy [3], u_ax, u_ay, u_bx, u_by;
    logic signed [2*CWD-1:0] u_p [4], u_p2 [4], u_m [4];
    cv_t           u_ma [4], u_mb [4];
    ev_t           u_E [3], u_area;
    logic          u_neg;
    logic [4:0]    u_x0, u_x1, u_y0, u_y1;
    logic [31:0]   u_tri, u_z0, u_inv;
    logic [15:0]   u_st;
    always_comb begin
        for (int e = 0; e < 3; e++) begin
            u_ma[e] = (us == U_M1) ? u_A[e] : u_B[e];
            u_mb[e] = (us == U_M1) ? u_dx[e] : u_dy[e];
        end
        u_ma[3] = (us == U_M1) ? u_ax : u_ay;
        u_mb[3] = (us == U_M1) ? u_by : u_bx;
        for (int i = 0; i < 4; i++) u_m[i] = u_ma[i] * u_mb[i];
    end
    assign u_neg  = u_area < 0;
    // consome o triângulo ao iniciar (ou descartar)
    assign tq_pop = (us == U_IDLE) && tq_v[tq_hd] && tq_rdy[tq_hd];

    // dz1 = z1 - z0, dz2 = z2 - z0 num único somador em pipeline
    logic        dz_v, dz_sel;
    logic [31:0] dz_a, dz_z0;
    logic [2:0]  dz_sl;
    logic [4:0]  dzp_v, dzp_sel;
    logic [2:0]  dzp_sl [5];
    logic [31:0] dz_r, u_z1, u_z2;
    logic        dz_ov;
    logic [4:0]  dz_fl;
    always_comb begin
        dz_v   = (us == U_M1 && !sl_v[sl_nx]) || (us == U_M2);
        dz_sel = (us == U_M2);
        dz_a   = dz_sel ? u_z2 : u_z1;
        dz_z0  = u_z0;
        dz_sl  = sl_nx;
    end
    krypton_fma_pipe u_dz (
        .clk(clk), .rst_n(rst_n), .adv(1'b1), .in_valid(dz_v), .is_int(1'b0), .int_neg(1'b0), .is_mul(1'b0),
        .a(dz_a), .b(FP_ONE), .c({~dz_z0[31], dz_z0[30:0]}), .rm(RM_RNE), .out_valid(dz_ov), .res(dz_r), .flags(dz_fl)
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin us <= U_IDLE; dzp_v <= '0; sl_nx <= '0; end
        else begin
            dzp_v <= {dzp_v[3:0], dz_v}; dzp_sel <= {dzp_sel[3:0], dz_sel};
            dzp_sl[0] <= dz_sl;
            for (int i = 1; i < 5; i++) dzp_sl[i] <= dzp_sl[i-1];
            if (dzp_v[4]) begin
                if (dzp_sel[4]) sl_dz2[dzp_sl[4]] <= dz_r; else sl_dz1[dzp_sl[4]] <= dz_r;
            end
            case (us)
                U_IDLE: if (tq_pop && !t_skip) begin
                    for (int e = 0; e < 3; e++) begin
                        automatic int a = (e + 1) % 3;
                        automatic int b = (e + 2) % 3;
                        u_A[e]  <= CWD'(vy[a]) - CWD'(vy[b]);
                        u_B[e]  <= CWD'(vx[b]) - CWD'(vx[a]);
                        u_dx[e] <= CWD'(t_ox) - CWD'(vx[a]);
                        u_dy[e] <= CWD'(t_oy) - CWD'(vy[a]);
                    end
                    u_ax <= CWD'(vx[1]) - CWD'(vx[0]); u_ay <= CWD'(vy[1]) - CWD'(vy[0]);
                    u_bx <= CWD'(vx[2]) - CWD'(vx[0]); u_by <= CWD'(vy[2]) - CWD'(vy[0]);
                    u_x0 <= t_x0; u_x1 <= t_x1; u_y0 <= t_y0; u_y1 <= t_y1;
                    u_z1 <= td[7*32 +: 32]; u_z2 <= td[8*32 +: 32]; u_tri <= tq_a[tq_hd];
                    us <= U_M1;
                end
                U_M1: if (!sl_v[sl_nx]) begin
                    for (int i = 0; i < 4; i++) u_p[i] <= u_m[i];
                    us <= U_M2;
                end
                U_M2: begin
                    for (int i = 0; i < 4; i++) u_p2[i] <= u_m[i];
                    us <= U_ADD;
                end
                U_ADD: begin
                    for (int e = 0; e < 3; e++) u_E[e] <= ev_t'(u_p[e]) + ev_t'(u_p2[e]);
                    u_area <= ev_t'(u_p[3]) - ev_t'(u_p2[3]);
                    us <= U_SUM;
                end
                U_SUM: begin
                    if (u_neg)
                        for (int e = 0; e < 3; e++) begin
                            u_E[e] <= -u_E[e]; u_A[e] <= -u_A[e]; u_B[e] <= -u_B[e];
                        end
                    us <= (u_area == 0) ? U_IDLE : U_RDY;
                end
                U_RDY: if (tv_take) begin us <= U_IDLE; sl_nx <= sl_nx + 3'd1; end
                default: us <= U_IDLE;
            endcase
        end
    end
    // constantes do triângulo corrente: gravadas quando ele deixa a fila
    always_ff @(posedge clk) if (tq_pop && !t_skip) begin
        u_z0 <= td[6*32 +: 32]; u_inv <= {1'b0, td[9*32 +: 31]}; u_st <= td[10*32 +: 16];
    end

    // =====================================================================
    // Varredura
    // =====================================================================
    typedef enum logic [1:0] { V_IDLE, V_ROW, V_MASK, V_STRIP } vst_t;
    vst_t        vs;
    logic        h_v;                            // faixa com posição calculada, à espera da cobertura
    ev_t         v_E [3], v_rE [3];
    cv_t         v_A [3], v_B [3];
    logic [2:0]  v_bias;
    logic [4:0]  v_x0, v_x1, v_y0, v_y1;
    logic [2:0]  v_sl;
    logic [1:0]  v_by, v_sy;
    logic [3:0]  v_mask;

    assign tv_take = (us == U_RDY) && (vs == V_IDLE) && !h_v;

    // rejeição trivial de uma linha de blocos
    logic [3:0]  row_m;
    ev_t         row_E [3];
    ev_t         v_c [3];                        // canto mais favorável do bloco, já com o desempate
    always_comb begin
        row_m = '0;
        for (int e = 0; e < 3; e++) row_E[e] = v_E[e] + ((ev_t'(v_B[e]) * $signed({1'b0, v_by})) <<< 11);
        for (int bx = 0; bx < 4; bx++) begin
            logic ok;
            ok = (3'(bx) >= {1'b0, v_x0[4:3]}) && (3'(bx) <= {1'b0, v_x1[4:3]});
            for (int e = 0; e < 3; e++) begin
                ev_t m;
                m = v_rE[e] + ((ev_t'(v_A[e]) * $signed({1'b0, 2'(bx)})) <<< 11) + v_c[e];
                if (m[$bits(ev_t)-1]) ok = 1'b0;
            end
            row_m[bx] = ok;
        end
    end

    // cobertura de uma faixa de 8x2 pixels
    logic [1:0]  s_bx, h_bx;
    logic [3:0]  h_y;
    logic [15:0] s_cov;
    ev_t         s_E [3], h_E [3], h_T [3];      // h_T: com o desempate, basta o sinal
    always_comb begin
        s_bx = '0;
        for (int i = 3; i >= 0; i--) if (v_mask[i]) s_bx = 2'(i);
        s_cov = '1;
        for (int e = 0; e < 3; e++) begin
            s_E[e] = v_rE[e] + ((ev_t'(v_A[e]) * $signed({1'b0, s_bx})) <<< 11)
                             + ((ev_t'(v_B[e]) * $signed({1'b0, v_sy})) <<< 9);
            for (int i = 0; i < 16; i++) begin
                ev_t v;
                v = h_T[e] + ((ev_t'(v_A[e]) * $signed({1'b0, 3'(i)})) <<< 8) + ((i >= 8) ? (ev_t'(v_B[e]) <<< 8) : ev_t'(0));
                if (v[$bits(ev_t)-1]) s_cov[i] = 1'b0;
            end
        end
        for (int i = 0; i < 16; i++) begin
            logic [4:0] x, y;
            x = {h_bx, 3'(i)}; y = {h_y, i[3]};
            if (x < v_x0 || x > v_x1 || y < v_y0 || y > v_y1) s_cov[i] = 1'b0;
        end
    end

    // faixa registrada: seus quads saem em meios quads (2 pixels por ciclo)
    logic        g_v, g_h;
    logic [15:0] g_cov;
    ev_t         g_E1, g_E2;
    cv_t         g_A1, g_B1, g_A2, g_B2;
    logic [2:0]  g_sl;
    logic [1:0]  g_bx;
    logic [3:0]  g_y;
    logic        g_b;
    logic        adv;
    logic [1:0]  g_q;
    logic [3:0]  g_qv, g_c4;
    always_comb begin
        for (int q = 0; q < 4; q++) g_qv[q] = |{g_cov[q*2 +: 2], g_cov[8 + q*2 +: 2]};
        g_q = '0;
        for (int q = 3; q >= 0; q--) if (g_qv[q]) g_q = 2'(q);
        g_c4 = {g_cov[8 + g_q*2 +: 2], g_cov[g_q*2 +: 2]};
    end
    wire g_last = g_h && ((g_qv & ~(4'd1 << g_q)) == 0);
    wire g_free = !g_v || (adv && g_last);
    wire h_free = !h_v || g_free;
    wire s_go   = (vs == V_STRIP) && h_free;

    wire strip_last = (v_sy == 2'd3) || ({v_by, v_sy} == v_y1[4:1]);
    wire [3:0] mask_nx = v_mask & ~(4'd1 << s_bx);
    wire row_last = (v_by == v_y1[4:3]);
    wire [1:0] sy_first = (v_by == v_y0[4:3]) ? v_y0[2:1] : 2'd0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin vs <= V_IDLE; g_v <= 1'b0; g_h <= 1'b0; h_v <= 1'b0; end
        else begin
            case (vs)
                V_IDLE: if (us == U_RDY && !h_v) begin
                    for (int e = 0; e < 3; e++) begin
                        v_E[e] <= u_E[e]; v_A[e] <= u_A[e]; v_B[e] <= u_B[e];
                        v_bias[e] <= !((u_A[e] > 0) || (u_A[e] == 0 && u_B[e] > 0));
                    end
                    v_x0 <= u_x0; v_x1 <= u_x1; v_y0 <= u_y0; v_y1 <= u_y1;
                    v_sl <= sl_nx; v_by <= u_y0[4:3];
                    vs <= V_ROW;
                end
                V_ROW: begin
                    v_rE <= row_E; v_sy <= sy_first;
                    for (int e = 0; e < 3; e++)
                        v_c[e] <= ((v_A[e] > 0) ? (ev_t'(v_A[e]) * 7) <<< 8 : ev_t'(0)) +
                                  ((v_B[e] > 0) ? (ev_t'(v_B[e]) * 7) <<< 8 : ev_t'(0)) - ev_t'({1'b0, v_bias[e]});
                    vs <= V_MASK;
                end
                V_MASK: begin
                    v_mask <= row_m;
                    if (row_m != 0) vs <= V_STRIP;
                    else if (row_last) vs <= V_IDLE;
                    else begin v_by <= v_by + 2'd1; vs <= V_ROW; end
                end
                V_STRIP: if (h_free) begin
                    if (strip_last) begin
                        v_sy <= sy_first; v_mask <= mask_nx;
                        if (mask_nx == 0) begin
                            if (row_last) vs <= V_IDLE;
                            else begin v_by <= v_by + 2'd1; vs <= V_ROW; end
                        end
                    end else v_sy <= v_sy + 2'd1;
                end
                default: vs <= V_IDLE;
            endcase
            if (h_free) begin
                h_v <= s_go; h_bx <= s_bx; h_y <= {v_by, v_sy};
                for (int e = 0; e < 3; e++) begin h_E[e] <= s_E[e]; h_T[e] <= s_E[e] - ev_t'({1'b0, v_bias[e]}); end
            end
            if (g_free) begin
                g_v <= h_v && (s_cov != 0);
                g_h <= 1'b0;
                if (h_v && s_cov != 0) begin
                    g_cov <= s_cov; g_E1 <= h_E[1]; g_E2 <= h_E[2];
                    g_A1 <= v_A[1]; g_B1 <= v_B[1]; g_A2 <= v_A[2]; g_B2 <= v_B[2];
                    g_sl <= v_sl; g_bx <= h_bx; g_y <= h_y; g_b <= r_buf;
                end
            end else if (g_v && adv) begin
                g_h <= !g_h;
                if (g_h) begin g_cov[g_q*2 +: 2] <= '0; g_cov[8 + g_q*2 +: 2] <= '0; end
            end
        end
    end
    always_comb begin
        q_emit = '0;
        if (g_v && adv && !g_h) q_emit[g_b] = 1'b1;
    end

    // fim do tile: lista esgotada e nada em setup/varredura
    assign done = (fs == F_END) && (tq_v == 0) && (us == U_IDLE) && (vs == V_IDLE) && !h_v && !g_v;
    assign busy = (fs != F_IDLE);

    // =====================================================================
    // Interpolação (2 pixels por ciclo)
    //   s0: E por pixel   s2: float   s7: l1,l2   s12: z0+l1*dz1   s17: z
    // =====================================================================
    localparam int LAT = 18;
    typedef struct packed {
        logic       b, h;
        logic [2:0] sl;
        logic [3:0] cov;
        logic [3:0] x, y;
    } side_t;
    logic [LAT-1:0] sv;
    side_t          sd [LAT];
    side_t          sd_n;
    assign sd_n = '{b: g_b, h: g_h, sl: g_sl, cov: g_c4, x: {g_bx, g_q}, y: g_y};

    ev_t p_e1 [2], p_e2 [2];
    always_ff @(posedge clk) if (adv && g_v) begin
        for (int i = 0; i < 2; i++) begin
            p_e1[i] <= g_E1 + ((ev_t'(g_A1) * $signed({1'b0, g_q, i[0]})) <<< 8) + (g_h ? (ev_t'(g_B1) <<< 8) : ev_t'(0));
            p_e2[i] <= g_E2 + ((ev_t'(g_A2) * $signed({1'b0, g_q, i[0]})) <<< 8) + (g_h ? (ev_t'(g_B2) <<< 8) : ev_t'(0));
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) sv <= '0;
        else if (adv) sv <= {sv[LAT-2:0], g_v};
    end
    always_ff @(posedge clk) if (adv) begin
        if (g_v) sd[0] <= sd_n;
        for (int i = 1; i < LAT; i++) if (sv[i-1]) sd[i] <= sd[i-1];
    end

    logic [1:0][31:0] f_e1, f_e2, r_l1, r_l2, r_z1, r_z;
    logic [1:0][31:0] l1_12, l2_7d, l1_17, l2_17;
    for (genvar i = 0; i < 2; i++) begin : g_px
        logic [4:0] fl0, fl1, fl2, fl3;
        logic       o0, o1, o2, o3;
        krypton_i2f #(.W(EW)) u_f1 (.clk(clk), .adv(adv), .v0(sv[0]), .v1(sv[1]), .x(p_e1[i]), .f(f_e1[i]));
        krypton_i2f #(.W(EW)) u_f2 (.clk(clk), .adv(adv), .v0(sv[0]), .v1(sv[1]), .x(p_e2[i]), .f(f_e2[i]));
        krypton_fma_pipe u_m1 (.clk(clk), .rst_n(rst_n), .adv(adv), .in_valid(sv[2]), .is_int(1'b0), .int_neg(1'b0),
            .is_mul(1'b1), .a(f_e1[i]), .b(sl_inv[sd[2].sl]), .c('0), .rm(RM_RNE), .out_valid(o0), .res(r_l1[i]), .flags(fl0));
        krypton_fma_pipe u_m2 (.clk(clk), .rst_n(rst_n), .adv(adv), .in_valid(sv[2]), .is_int(1'b0), .int_neg(1'b0),
            .is_mul(1'b1), .a(f_e2[i]), .b(sl_inv[sd[2].sl]), .c('0), .rm(RM_RNE), .out_valid(o1), .res(r_l2[i]), .flags(fl1));
        krypton_fma_pipe u_z1 (.clk(clk), .rst_n(rst_n), .adv(adv), .in_valid(sv[7]), .is_int(1'b0), .int_neg(1'b0),
            .is_mul(1'b0), .a(r_l1[i]), .b(sl_dz1[sd[7].sl]), .c(sl_z0[sd[7].sl]), .rm(RM_RNE), .out_valid(o2),
            .res(r_z1[i]), .flags(fl2));
        krypton_fma_pipe u_z2 (.clk(clk), .rst_n(rst_n), .adv(adv), .in_valid(sv[12]), .is_int(1'b0), .int_neg(1'b0),
            .is_mul(1'b0), .a(l2_7d[i]), .b(sl_dz2[sd[12].sl]), .c(r_z1[i]), .rm(RM_RNE), .out_valid(o3),
            .res(r_z[i]), .flags(fl3));
    end
    // atrasos em buffer circular: uma posição escrita por ciclo
    krypton_delay #(.W(128), .D(5)) u_d1 (.clk(clk), .rst_n(rst_n), .adv(adv), .v(sv[7]),
                                          .d({r_l1, r_l2}), .q({l1_12, l2_7d}));
    krypton_delay #(.W(128), .D(5)) u_d2 (.clk(clk), .rst_n(rst_n), .adv(adv), .v(sv[12]),
                                          .d({l1_12, l2_7d}), .q({l1_17, l2_17}));

    // recorte de profundidade a [0, 1]
    function automatic logic [31:0] zclamp(input logic [31:0] z);
        if (z[31] || fp_is_nan(z)) return 32'h0;
        if (z[30:0] > FP_ONE[30:0]) return FP_ONE;
        return z;
    endfunction

    // junta os dois meios quads
    logic [1:0][31:0] h_l1, h_l2, h_z;
    wire side_t so = sd[LAT-1];
    assign q_valid = sv[LAT-1] && so.h;
    assign adv     = !(q_valid && !q_ready);
    always_ff @(posedge clk) if (adv && sv[LAT-1] && !so.h) begin
        h_l1 <= l1_17; h_l2 <= l2_17; h_z <= {zclamp(r_z[1]), zclamp(r_z[0])};
    end
    assign q_buf = so.b; assign q_x = {so.x, 1'b0}; assign q_y = {so.y, 1'b0}; assign q_cov = so.cov;
    assign q_state = sl_st[so.sl]; assign q_tri = sl_tri[so.sl];
    assign q_l1 = {l1_17, h_l1}; assign q_l2 = {l2_17, h_l2};
    assign q_z  = {zclamp(r_z[1]), zclamp(r_z[0]), h_z};

    // =====================================================================
    // Slots de triângulo: livres quando varridos e sem quads no pipeline
    // =====================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sl_v <= '0; sl_open <= '0;
            for (int i = 0; i < NS; i++) sl_n[i] <= '0;
        end else begin
            for (int i = 0; i < NS; i++) begin
                logic inc, dec;
                inc = g_v && adv && g_sl == 3'(i);
                dec = sv[LAT-1] && adv && so.sl == 3'(i);
                sl_n[i] <= sl_n[i] + (inc ? 6'd1 : 6'd0) - (dec ? 6'd1 : 6'd0);
                if (sl_v[i] && !sl_open[i] && sl_n[i] == 0 && !(g_v && g_sl == 3'(i))) sl_v[i] <= 1'b0;
            end
            // varredura terminada e última faixa entregue: o slot só espera os quads em voo
            if (vs == V_IDLE && !h_v) sl_open[v_sl] <= 1'b0;
            if (tv_take) begin sl_v[sl_nx] <= 1'b1; sl_open[sl_nx] <= 1'b1; end
        end
    end
    // constantes: escritas em U_M1 com o slot livre; dz1/dz2 chegam 5 ciclos depois, antes do
    // primeiro quad alcançar os FMAs de Z
    always_ff @(posedge clk) if (us == U_M1 && !sl_v[sl_nx]) begin
        sl_tri[sl_nx] <= u_tri; sl_inv[sl_nx] <= u_inv; sl_z0[sl_nx] <= u_z0; sl_st[sl_nx] <= u_st;
    end

`ifndef SYNTHESIS
    logic [31:0] pf_scan, pf_empty, pf_setw, pf_fetchw, pf_stall;
    always_ff @(posedge clk) begin
        if (!rst_n) begin pf_scan <= 0; pf_empty <= 0; pf_setw <= 0; pf_fetchw <= 0; pf_stall <= 0; end
        else begin
            if (s_go) begin pf_scan <= pf_scan + 1; if (s_cov == 0) pf_empty <= pf_empty + 1; end
            if (vs == V_IDLE && us != U_IDLE && us != U_RDY) pf_setw <= pf_setw + 1;
            if (vs == V_IDLE && us == U_IDLE && fs != F_IDLE && !tq_pop) pf_fetchw <= pf_fetchw + 1;
            if (!adv) pf_stall <= pf_stall + 1;
        end
    end
    final if ($test$plusargs("krperf"))
        $display("perf raster: faixas=%0d vazias=%0d espera_setup=%0d espera_busca=%0d parado=%0d",
                 pf_scan, pf_empty, pf_setw, pf_fetchw, pf_stall);
`endif
endmodule

/** Inteiro com sinal -> binary32 (RNE) em 2 estágios. */
module krypton_i2f #(
    parameter int W = 52
)(
    input  wire                clk,
    input  wire                adv, v0, v1,
    input  wire signed [W-1:0] x,
    output logic [31:0]        f
);
    logic [W-1:0] m, n;
    logic [5:0]   lz;
    always_comb begin
        m  = x[W-1] ? -x : x;
        lz = 6'(krypton_fp_pkg::lzc128({m, {(128-W){1'b0}}}));
        n  = m << lz;
    end
    logic        s1, z1, g1, t1;
    logic [23:0] m1;
    logic [7:0]  e1;
    always_ff @(posedge clk) if (adv) begin
        if (v0) begin
            s1 <= x[W-1]; z1 <= (x == 0);
            m1 <= n[W-1 -: 24]; g1 <= n[W-25]; t1 <= |n[W-26:0];
            e1 <= 8'(127 + W - 1) - 8'(lz);
        end
        if (v1) f <= z1 ? 32'h0 : {s1, {e1, m1[22:0]} + 31'(g1 & (t1 | m1[0]))};
    end
endmodule

/** Atraso de D ciclos (com adv) em buffer circular. */
module krypton_delay #(
    parameter int W = 32,
    parameter int D = 5
)(
    input  wire          clk,
    input  wire          rst_n,
    input  wire          adv, v,
    input  wire  [W-1:0] d,
    output logic [W-1:0] q
);
    logic [W-1:0]         m [D];
    logic [$clog2(D)-1:0] p;
    assign q = m[p];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) p <= '0;
        else if (adv) p <= (int'(p) == D - 1) ? '0 : p + 1'b1;
    end
    always_ff @(posedge clk) if (adv && v) m[p] <= d;
endmodule
