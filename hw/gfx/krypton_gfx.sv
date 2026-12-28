`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_gfx
 * @brief Frontend gráfico global: binner de triângulos em tiles e alocador de tiles.
 *
 *  DRAW:
 *   1. lê o descritor do render target (64 B);
 *   2. binning: para cada registro de triângulo (em ordem), calcula o retângulo
 *      envolvente em tiles, descarta os tiles que nenhuma aresta deixa cobrir e
 *      anexa o índice à lista dos demais (1 tile por ciclo). A lista é uma
 *      cadeia de chunks de 64 B (15 índices + ponteiro para o próximo chunk); o
 *      primeiro chunk do tile t fica em bin_base + t*64, os demais são alocados
 *      sequencialmente depois deles. Um registro pode encadear os triângulos extras
 *      do recorte ([19:17] do estado = quantos, w12 = índice do primeiro). Contador e chunk corrente de cada tile
 *      ficam on-chip;
 *   3. rasterização: os SMs pedem tiles; cada concessão leva o id e o número de
 *      triângulos do tile. Termina quando todos os tiles foram entregues e
 *      todos os SMs ficaram ociosos.
 */
module krypton_gfx
    import krypton_pkg::*;
#(
    parameter int NC        = 4,
    parameter int TILE      = 32,
    parameter int MAX_TILES = 4096
)(
    input  wire              clk,
    input  wire              rst_n,

    input  wire              draw_start,
    input  wire  [31:0]      draw_args [7],   // tri_base, tri_count, rt_desc, fs_pc, fs_args, bin_pool, pool_size
    output logic             draw_binned,
    output logic             gfx_idle,
    output gfx_cfg_t         cfg,

    input  wire  [NC-1:0]    tile_req,
    output logic [NC-1:0]    tile_gnt,
    output logic [15:0]      tile_id,
    output logic [15:0]      tile_x, tile_y,
    output logic [15:0]      tile_cnt,
    output logic             tile_none,
    input  wire  [NC-1:0]    sm_idle,

    output logic             mreq_valid,
    input  wire              mreq_ready,
    output mreq_t            mreq,
    input  wire              mrsp_valid,
    input  mrsp_t            mrsp,

    output logic [31:0]      perf_tris,
    output logic [31:0]      perf_bins,
    output logic             overflow
);
    localparam int TW  = $clog2(MAX_TILES);
    localparam int TSH = $clog2(TILE);
    localparam int CW  = (NC > 1) ? $clog2(NC) : 1;

    typedef enum logic [2:0] { G_IDLE, G_RTD_REQ, G_RTD_WAIT, G_INIT, G_BIN, G_ACKS, G_RASTER } gst_t;
    gst_t st;

    logic [31:0]   tri_count, rt_desc, pool_end, alloc;
    logic [TW:0]   ntiles, init_i;
    logic [15:0]   outst;                        // escritas sem confirmação

    // Lista de cada tile: contagem, posição no chunk corrente (0..14) e chunk corrente
    typedef struct packed {
        logic [15:0] cnt;
        logic [3:0]  slot;
        logic [31:0] cur;
    } bin_t;
    localparam int BW = $bits(bin_t);
    logic          b_re, b_we;
    logic [TW-1:0] b_ra, b_wa;
    bin_t          b_rd, b_wd;
    krypton_ram_1r1w #(.DEPTH(MAX_TILES), .W(BW), .WE_W(BW)) u_bins (
        .clk(clk), .re(b_re), .ra(b_ra), .rd(b_rd), .we(b_we), .wa(b_wa), .wd(b_wd));

    // =====================================================================
    // Busca antecipada de triângulos (respostas podem chegar fora de ordem)
    // =====================================================================
    localparam int PQ = 8, PW = $clog2(PQ);
    logic [PQ-1:0]  pq_v, pq_rdy;
    logic [191:0]   pq_xy   [PQ];
    logic [35:0]    pq_st   [PQ];                // {índice dos extras, quantos, descartado}
    logic [PW-1:0]  pq_hd, pq_tl;
    logic [31:0]    f_i, u_i;                    // próximo a pedir / a consumir
    logic           pq_pop;
    wire            f_req = (st == G_BIN) && (f_i != tri_count) && !pq_v[pq_tl];

    // =====================================================================
    // Retângulo envolvente e equações de aresta do triângulo
    // =====================================================================
    typedef logic signed [51:0] ev_t;
    typedef logic signed [24:0] cv_t;
    typedef enum logic [3:0] { T_IDLE, T_DEC, T_M1, T_M2, T_ADD, T_SUM, T_CORN, T_WALK, T_XREQ, T_XWAIT } tst_t;
    tst_t          ts;
    logic signed [31:0] vx [3], vy [3];
    logic signed [31:0] mnx, mxx, mny, mxy;
    logic          v_skip;
    logic [31:0]   v_i, x_idx;                   // índice do registro corrente / próximo encadeado
    logic [2:0]    x_cnt;                        // encadeados que faltam
    wire           x_rsp = (ts == T_XWAIT) && mrsp_valid && mrsp.tag[0] && mrsp.tag[4];
    logic          t_skip, t_range;
    always_ff @(posedge clk) if (pq_pop || x_rsp) begin
        for (int i = 0; i < 3; i++) begin
            vx[i] <= x_rsp ? mrsp.rdata[(2*i)*32 +: 32]   : pq_xy[pq_hd][(2*i)*32 +: 32];
            vy[i] <= x_rsp ? mrsp.rdata[(2*i+1)*32 +: 32] : pq_xy[pq_hd][(2*i+1)*32 +: 32];
        end
        v_skip <= x_rsp ? mrsp.rdata[10*32 + 16] : pq_st[pq_hd][0];
        v_i    <= x_rsp ? x_idx : u_i;
        x_cnt  <= x_rsp ? x_cnt - 3'd1 : pq_st[pq_hd][3:1];
        x_idx  <= x_rsp ? x_idx + 32'd1 : pq_st[pq_hd][35:4];
    end
    always_comb begin
        t_range = 1'b0;
        mnx = vx[0]; mxx = vx[0]; mny = vy[0]; mxy = vy[0];
        for (int i = 0; i < 3; i++) begin
            if (vx[i] < mnx) mnx = vx[i];
            if (vx[i] > mxx) mxx = vx[i];
            if (vy[i] < mny) mny = vy[i];
            if (vy[i] > mxy) mxy = vy[i];
            if (vx[i][31:23] != {9{vx[i][31]}} || vy[i][31:23] != {9{vy[i][31]}}) t_range = 1'b1;
        end
        // em pixels (conservador)
        mnx = mnx >>> 8; mxx = mxx >>> 8; mny = mny >>> 8; mxy = mxy >>> 8;
        t_skip = v_skip || t_range ||
                 mxx < 0 || mxy < 0 || mnx >= $signed({16'b0, cfg.width}) || mny >= $signed({16'b0, cfg.height});
        if (mnx < 0) mnx = 0;
        if (mny < 0) mny = 0;
        if (mxx >= $signed({16'b0, cfg.width}))  mxx = $signed({16'b0, cfg.width}) - 1;
        if (mxy >= $signed({16'b0, cfg.height})) mxy = $signed({16'b0, cfg.height}) - 1;
    end

    logic [15:0]   tx0, tx1, ty1, tx, ty;
    logic [TW-1:0] t_row, t_idx;                 // índice linear do início da linha e corrente
    logic          t_test;                       // retângulo com mais de uma linha e coluna: testa as arestas
    cv_t           e_A [3], e_B [3], e_dx [3], e_dy [3], e_ax, e_ay, e_bx, e_by;
    cv_t           m_a [4], m_b [4];
    logic signed [49:0] m_r [4], m_p [4], m_p2 [4];
    ev_t           e_row [3], e_E [3], e_area, e_max [3], e_c [3];
    logic [2:0]    e_bias;
    always_comb begin
        for (int e = 0; e < 3; e++) begin
            m_a[e] = (ts == T_M1) ? e_A[e]  : e_B[e];
            m_b[e] = (ts == T_M1) ? e_dx[e] : e_dy[e];
        end
        m_a[3] = (ts == T_M1) ? e_ax : e_ay;
        m_b[3] = (ts == T_M1) ? e_by : e_bx;
        for (int i = 0; i < 4; i++) m_r[i] = m_a[i] * m_b[i];
    end
    // um tile é vazio se alguma aresta for negativa no seu pixel mais favorável
    logic t_empty;
    always_comb begin
        t_empty = 1'b0;
        for (int e = 0; e < 3; e++) begin
            e_max[e] = e_E[e] + e_c[e];
            if (e_max[e][$bits(ev_t)-1]) t_empty = t_test;
        end
    end

    // =====================================================================
    // Anexação: o tile lido no ciclo anterior ganha uma entrada (1 tile por ciclo)
    // =====================================================================
    logic          a_v, a_linked;
    logic [TW-1:0] a_idx;
    logic [31:0]   a_tri, a_new;
    wire           a_need = (b_rd.slot == 4'd15) && !a_linked;   // chunk cheio: encadeia outro
    wire           a_ovf  = a_v && a_need && (alloc + 64 > pool_end);
    wire           a_done = a_v && (a_ovf || (!a_need && mreq_ready));
    wire           t_step = (ts == T_WALK) && (t_empty || !a_v || a_done);
    wire           t_push = t_step && !t_empty;
    wire           t_last = (tx == tx1) && (ty == ty1);
    wire [31:0]    a_cur  = a_linked ? a_new : b_rd.cur;
    wire [3:0]     a_slot = a_linked ? 4'd0 : b_rd.slot;

    assign pq_pop = (ts == T_IDLE) && pq_v[pq_hd] && pq_rdy[pq_hd];

    // ---------------- alocação de tiles ----------------
    logic [TW:0]   next_tile;
    logic [15:0]   nx, ny;
    logic          nt_rdy;                       // contagem de next_tile já lida
    logic [CW-1:0] rr;
    logic          g_any;
    logic [CW-1:0] g_sel;
    always_comb begin
        g_any = 1'b0; g_sel = '0;
        for (int i = 1; i <= NC; i++) begin
            int k;
            k = (int'(rr) + i) % NC;
            if (!g_any && tile_req[k]) begin g_any = 1'b1; g_sel = CW'(k); end
        end
        tile_gnt = '0;
        tile_none = (next_tile >= ntiles);
        if (st == G_RASTER && g_any && (nt_rdy || tile_none)) tile_gnt[g_sel] = 1'b1;
        tile_id  = 16'(next_tile);
        tile_x   = nx; tile_y = ny;
        tile_cnt = b_rd.cnt;
    end

    // ---------------- portas da memória de listas ----------------
    always_comb begin
        b_re = t_push || (st == G_RASTER && !nt_rdy && !tile_none);
        b_ra = (st == G_RASTER) ? next_tile[TW-1:0] : t_idx;
        b_we = 1'b0; b_wa = a_idx;
        b_wd.cnt = b_rd.cnt + 16'd1; b_wd.slot = a_slot + 4'd1; b_wd.cur = a_cur;
        if (st == G_INIT) begin
            b_we = 1'b1; b_wa = init_i[TW-1:0];
            b_wd = '{cnt: '0, slot: '0, cur: cfg.bin_base + (32'(init_i) << 6)};
        end else if (a_done && !a_ovf) b_we = 1'b1;
    end

    // ---------------- memória ----------------
    always_comb begin
        mreq_valid = 1'b0;
        mreq = '0;
        if (st == G_RTD_REQ) begin
            mreq_valid = 1'b1; mreq.addr = {rt_desc[31:6], 6'b0}; mreq.tag = 12'd1;
        end else if (a_v && !a_ovf) begin
            mreq_valid = 1'b1; mreq.we = 1'b1; mreq.addr = a_cur;
            if (a_need) begin                    // ponteiro do próximo chunk na palavra 15 do atual
                mreq.wdata[15*32 +: 32] = alloc; mreq.wmask[60 +: 4] = 4'hF;
            end else begin
                mreq.wdata[a_slot*32 +: 32] = a_tri; mreq.wmask[a_slot*4 +: 4] = 4'hF;
            end
        end else if (ts == T_XREQ) begin
            mreq_valid = 1'b1; mreq.addr = cfg.tri_base + (x_idx << 6); mreq.tag = 12'h011;
        end else if (f_req) begin
            mreq_valid = 1'b1; mreq.addr = cfg.tri_base + (f_i << 6); mreq.tag = 12'({pq_tl, 1'b1});
        end
    end
    wire f_go = f_req && !(a_v && !a_ovf) && (ts != T_XREQ) && mreq_ready;
    wire x_go = (ts == T_XREQ) && !(a_v && !a_ovf) && mreq_ready;

    assign draw_binned = (st == G_RASTER);
    assign gfx_idle    = (st == G_IDLE);

    always_ff @(posedge clk) begin
        if (st == G_BIN && mrsp_valid && mrsp.tag[0] && !mrsp.tag[4]) begin
            pq_xy[mrsp.tag[1 +: PW]] <= mrsp.rdata[191:0]; pq_st[mrsp.tag[1 +: PW]] <= {mrsp.rdata[12*32 +: 32], mrsp.rdata[10*32 + 16 +: 4]};
        end
        // equações de aresta avaliadas no centro do primeiro pixel do primeiro tile
        case (ts)
            T_DEC: begin
                for (int e = 0; e < 3; e++) begin
                    automatic int a = (e + 1) % 3;
                    automatic int b = (e + 2) % 3;
                    e_A[e]  <= 25'(vy[a]) - 25'(vy[b]);
                    e_B[e]  <= 25'(vx[b]) - 25'(vx[a]);
                    e_dx[e] <= 25'(((mnx >>> TSH) <<< (TSH + 8)) + 128) - 25'(vx[a]);
                    e_dy[e] <= 25'(((mny >>> TSH) <<< (TSH + 8)) + 128) - 25'(vy[a]);
                end
                e_ax <= 25'(vx[1]) - 25'(vx[0]); e_ay <= 25'(vy[1]) - 25'(vy[0]);
                e_bx <= 25'(vx[2]) - 25'(vx[0]); e_by <= 25'(vy[2]) - 25'(vy[0]);
            end
            T_M1: for (int i = 0; i < 4; i++) m_p[i] <= m_r[i];
            T_M2: for (int i = 0; i < 4; i++) m_p2[i] <= m_r[i];
            T_ADD: begin
                for (int e = 0; e < 3; e++) e_E[e] <= ev_t'(m_p[e]) + ev_t'(m_p2[e]);
                e_area <= ev_t'(m_p[3]) - ev_t'(m_p2[3]);
            end
            T_SUM: for (int e = 0; e < 3; e++) begin
                automatic cv_t na = (e_area < 0) ? -e_A[e] : e_A[e];
                automatic cv_t nb = (e_area < 0) ? -e_B[e] : e_B[e];
                e_A[e] <= na; e_B[e] <= nb;
                e_E[e] <= (e_area < 0) ? -e_E[e] : e_E[e]; e_row[e] <= (e_area < 0) ? -e_E[e] : e_E[e];
                e_bias[e] <= !((na > 0) || (na == 0 && nb > 0));
            end
            T_CORN: for (int e = 0; e < 3; e++)      // canto mais favorável do tile, já com o desempate
                e_c[e] <= ((e_A[e] > 0) ? (ev_t'(e_A[e]) <<< (8 + TSH)) - (ev_t'(e_A[e]) <<< 8) : ev_t'(0)) +
                          ((e_B[e] > 0) ? (ev_t'(e_B[e]) <<< (8 + TSH)) - (ev_t'(e_B[e]) <<< 8) : ev_t'(0)) - ev_t'({1'b0, e_bias[e]});
            T_WALK: if (t_step) for (int e = 0; e < 3; e++) begin
                if (tx == tx1) begin
                    e_row[e] <= e_row[e] + (ev_t'(e_B[e]) <<< (8 + TSH));
                    e_E[e]   <= e_row[e] + (ev_t'(e_B[e]) <<< (8 + TSH));
                end else e_E[e] <= e_E[e] + (ev_t'(e_A[e]) <<< (8 + TSH));
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= G_IDLE; ts <= T_IDLE; outst <= '0; perf_tris <= '0; perf_bins <= '0; overflow <= 1'b0; rr <= '0;
            a_v <= 1'b0; a_linked <= 1'b0; pq_v <= '0; pq_rdy <= '0; pq_hd <= '0; pq_tl <= '0; nt_rdy <= 1'b0;
        end else begin
            // confirmações das escritas
            begin
                logic inc, dec;
                inc = mreq_valid && mreq_ready && mreq.we;
                dec = mrsp_valid && !mrsp.tag[0];
                outst <= outst + (inc ? 16'd1 : 16'd0) - (dec ? 16'd1 : 16'd0);
            end
            case (st)
                G_IDLE: if (draw_start) begin
                    cfg.tri_base <= draw_args[0];
                    tri_count    <= draw_args[1];
                    rt_desc      <= draw_args[2];
                    cfg.bin_base <= draw_args[5];
                    pool_end     <= draw_args[5] + draw_args[6];
                    st <= G_RTD_REQ;
                end
                G_RTD_REQ: if (mreq_ready) st <= G_RTD_WAIT;
                G_RTD_WAIT: if (mrsp_valid && mrsp.tag[0]) begin
                    logic [15:0] wdt, hgt;
                    logic [31:0] ntx, nty;
                    wdt = mrsp.rdata[2*32 +: 16];
                    hgt = mrsp.rdata[3*32 +: 16];
                    ntx = (32'(wdt) + TILE - 1) >> TSH;
                    nty = (32'(hgt) + TILE - 1) >> TSH;
                    cfg.color_base  <= mrsp.rdata[0*32 +: 32];
                    cfg.color_pitch <= mrsp.rdata[1*32 +: 32];
                    cfg.width       <= wdt;
                    cfg.height      <= hgt;
                    cfg.depth_base  <= mrsp.rdata[4*32 +: 32];
                    cfg.depth_pitch <= mrsp.rdata[5*32 +: 32];
                    cfg.clear_color <= mrsp.rdata[6*32 +: 32];
                    cfg.clear_depth <= mrsp.rdata[7*32 +: 32];
                    cfg.flags       <= mrsp.rdata[8*32 +: 8];
                    cfg.tiles_x     <= 16'(ntx);
                    cfg.tiles_y     <= 16'(nty);
                    ntiles          <= (TW+1)'(ntx * nty);
                    alloc           <= cfg.bin_base + ((ntx * nty) << 6);
                    init_i <= '0;
                    st <= G_INIT;
                end
                G_INIT: begin
                    init_i <= init_i + 1;
                    f_i <= '0; u_i <= '0;
                    if (init_i + 1 >= ntiles) st <= G_BIN;
                end
                G_BIN: if (u_i == tri_count && ts == T_IDLE && !a_v) st <= G_ACKS;
                G_ACKS: if (outst == 0) begin next_tile <= '0; nx <= '0; ny <= '0; nt_rdy <= 1'b0; st <= G_RASTER; end
                G_RASTER: begin
                    nt_rdy <= 1'b1;
                    if (g_any && (nt_rdy || tile_none)) begin
                        rr <= g_sel;
                        if (!tile_none) begin
                            next_tile <= next_tile + 1; nt_rdy <= 1'b0;
                            if (nx + 16'd1 == cfg.tiles_x) begin nx <= '0; ny <= ny + 16'd1; end
                            else nx <= nx + 16'd1;
                        end
                    end
                    if (tile_none && (&sm_idle) && !g_any) st <= G_IDLE;
                end
                default: st <= G_IDLE;
            endcase

            // ---------------- busca antecipada ----------------
            if (f_go) begin pq_v[pq_tl] <= 1'b1; pq_rdy[pq_tl] <= 1'b0; pq_tl <= pq_tl + 1'b1; f_i <= f_i + 1; end
            if (st == G_BIN && mrsp_valid && mrsp.tag[0] && !mrsp.tag[4]) pq_rdy[mrsp.tag[1 +: PW]] <= 1'b1;
            if (pq_pop) begin pq_v[pq_hd] <= 1'b0; pq_hd <= pq_hd + 1'b1; end

            // ---------------- percurso dos tiles do triângulo ----------------
            case (ts)
                T_IDLE: if (pq_pop) ts <= T_DEC;
                T_DEC: begin
                    perf_tris <= perf_tris + 1;
                    tx0 <= 16'(mnx >>> TSH); tx1 <= 16'(mxx >>> TSH); ty1 <= 16'(mxy >>> TSH);
                    tx  <= 16'(mnx >>> TSH); ty  <= 16'(mny >>> TSH);
                    t_row <= TW'(32'(mny >>> TSH) * 32'(cfg.tiles_x) + 32'(mnx >>> TSH));
                    t_idx <= TW'(32'(mny >>> TSH) * 32'(cfg.tiles_x) + 32'(mnx >>> TSH));
                    t_test <= (mnx >>> TSH) != (mxx >>> TSH) && (mny >>> TSH) != (mxy >>> TSH);
                    if (t_skip) begin ts <= (x_cnt != 0) ? T_XREQ : T_IDLE; if (x_cnt == 0) u_i <= u_i + 1; end
                    else if ((mnx >>> TSH) != (mxx >>> TSH) && (mny >>> TSH) != (mxy >>> TSH)) ts <= T_M1;
                    else ts <= T_WALK;
                end
                T_M1: ts <= T_M2;
                T_M2: ts <= T_ADD;
                T_ADD: ts <= T_SUM;
                T_SUM: ts <= T_CORN;
                T_CORN: ts <= T_WALK;
                T_WALK: if (t_step) begin
                    if (t_last) begin ts <= (x_cnt != 0) ? T_XREQ : T_IDLE; if (x_cnt == 0) u_i <= u_i + 1; end
                    else if (tx == tx1) begin
                        tx <= tx0; ty <= ty + 16'd1;
                        t_row <= t_row + TW'(cfg.tiles_x); t_idx <= t_row + TW'(cfg.tiles_x);
                    end else begin tx <= tx + 16'd1; t_idx <= t_idx + 1'b1; end
                end
                T_XREQ: if (x_go) ts <= T_XWAIT;
                T_XWAIT: if (x_rsp) ts <= T_DEC;
                default: ts <= T_IDLE;
            endcase

            // ---------------- anexação ----------------
            if (t_push) begin a_v <= 1'b1; a_idx <= t_idx; a_tri <= v_i; a_linked <= 1'b0; end
            else if (a_done) begin a_v <= 1'b0; a_linked <= 1'b0; end
            if (a_done && !a_ovf) perf_bins <= perf_bins + 1;
            if (a_ovf) overflow <= 1'b1;         // pool esgotado: a entrada é descartada
            if (a_v && a_need && !a_ovf && mreq_ready) begin
                a_new <= alloc; alloc <= alloc + 64; a_linked <= 1'b1;
            end
        end
    end

endmodule
