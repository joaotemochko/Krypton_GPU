`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_pixel
 * @brief Backend de pixels de um SM: rasterizador + early-Z + tile buffers + ROP.
 *
 *  Rasterizador: ver krypton_raster (varredura hierárquica, interpolação em pipeline).
 *  Early-Z e ordem: 1 quad por ciclo. Cada pixel coberto recebe uma senha; até 3
 *    fragmentos do mesmo pixel são sombreados ao mesmo tempo e o ROP os aplica na ordem
 *    das senhas (ordem das primitivas). Só há espera se a senha acabar ou se um teste
 *    antecipado de Z depender de um fragmento late-Z ainda em voo. Quads totalmente
 *    ocultos não são sombreados.
 *  Tile buffers: dois (um rasteriza enquanto o outro drena/resolve). Cor RGBA8 e Z
 *    float em 4 bancos de SRAM síncrona 1R1W, um por posição do quad
 *    2x2; fast-clear por bit (pixels limpos não são lidos nem escritos).
 *  ROP: um registro de espera por warp (o KR.ROP nunca bloqueia o núcleo). 1 quad (4
 *    pixels) por ciclo em 3 estágios: confere as senhas; lê cor/Z só se houver
 *    blending/late-Z; mistura, grava e chama a próxima senha.
 *  Fila de fragmentos: espera encher um warp antes de entregar (até 24 ciclos), o que
 *    aumenta a ocupação das lanes.
 *  Resolve: 2 linhas de 64 B a cada 8 leituras de quad.
 */
module krypton_pixel
    import krypton_pkg::*;
    import krypton_fp_pkg::*;
#(
    parameter int NT   = 8,
    parameter int NW   = 8,
    parameter int TILE = 32,
    parameter int QD   = 8       // profundidade da fila de quads
)(
    input  wire                  clk,
    input  wire                  rst_n,

    input  gfx_cfg_t             cfg,
    input  wire                  active,          // frontend em fase de rasterização

    output logic                 tile_req,
    input  wire                  tile_gnt,
    input  wire  [15:0]          tile_id,
    input  wire  [15:0]          tile_x, tile_y,
    input  wire  [15:0]          tile_cnt,
    input  wire                  tile_none,
    output logic                 idle,

    // fragmentos para o núcleo
    input  wire                  frag_req_valid,
    input  wire  [$clog2(NW)-1:0] frag_req_w,
    input  wire  [NT-1:0]        frag_req_mask,
    output logic                 frag_req_ready,
    output logic                 frag_avail,      // há o bastante na fila para atender um warp
    output logic [NT-1:0][31:0]  frag_pos,
    output logic [NT-1:0][31:0]  frag_l1,
    output logic [NT-1:0][31:0]  frag_l2,
    output logic [NT-1:0][31:0]  frag_z,
    output logic [NT-1:0][31:0]  frag_tri,

    // ROP
    input  wire                  rop_valid,       // sempre aceito: o núcleo confere rop_pend antes
    input  wire  [$clog2(NW)-1:0] rop_w,
    output logic [NW-1:0][NT-1:0] rop_pend,       // lanes com fragmento à espera no ROP
    input  wire  [NT-1:0]        rop_mask,
    input  wire  [NT-1:0][31:0]  rop_pos,
    input  wire  [NT-1:0][31:0]  rop_color,
    input  wire  [NT-1:0][31:0]  rop_depth,

    // memória
    output logic                 mreq_valid,
    input  wire                  mreq_ready,
    output mreq_t                mreq,
    input  wire                  mrsp_valid,
    input  mrsp_t                mrsp,

    output logic [31:0]          perf_quads,
    output logic [31:0]          perf_pixels
);
    localparam int TSH = $clog2(TILE);
    localparam int TQ  = TILE * TILE / 4;        // quads por tile
    localparam int AW  = $clog2(TQ);             // {y[4:1], x[4:1]}
    localparam int LPR = TILE * 4 / 64;          // linhas de 64 B por linha do tile
    localparam int NQ  = NT / 4;                 // quads por warp
    localparam int QW  = $clog2(QD);

    localparam logic [31:0] F_VALID = 32'h4000_0000, F_COV = 32'h2000_0000, F_OWN = 32'h1000_0000,
                            F_DONE  = 32'h8000_0000;

    function automatic logic zcmp(input logic [2:0] f, input logic [31:0] z, input logic [31:0] d);
        case (f)
            3'd0: return 1'b0;
            3'd1: return fp_lt(z, d);
            3'd2: return fp_eq(z, d);
            3'd3: return fp_le(z, d);
            3'd4: return fp_lt(d, z);
            3'd5: return !fp_eq(z, d);
            3'd6: return fp_le(d, z);
            default: return 1'b1;
        endcase
    endfunction

    // =====================================================================
    // Estado dos tile buffers
    // =====================================================================
    typedef enum logic [2:0] { B_FREE, B_LOAD, B_RAST, B_DRAIN, B_RESOLVE } bst_t;
    bst_t            b_st   [2];
    logic [15:0]     b_tx   [2], b_ty [2];
    logic [15:0]     b_infl [2];                 // fragmentos em voo (sombreamento/ROP)
    logic [15:0]     b_qp   [2];                 // quads no pipeline do rasterizador
    // estado por pixel (krypton_tile_tags), lido nos endereços de cada estágio, [buffer][banco]
    logic [1:0]      tk_n [2][4], tk_s [2][4], tk_o [2][4];  // em ez_a: próxima senha/atendida; em o0_a: atendida
    logic [3:0]      lzp [2];                                // em ez_a: há fragmento late-Z em voo
    logic [3:0]      cclr1 [2], cclr2 [2], cclrm [2];        // cor ainda no valor de limpeza: em o1_a, o2_a, m_a
    logic [3:0]      dclrz [2], dclr2 [2], dclrm [2];        // Z idem: em ez_a, o2_a, m_a

    // portas das memórias, [buffer][banco]
    logic [3:0]      c_re [2], d_re [2], c_we [2], d_we [2];
    logic [AW-1:0]   c_ra [2][4], d_ra [2][4], c_wa [2][4], d_wa [2][4];
    logic [31:0]     c_rd [2][4], d_rd [2][4], c_wd [2][4], d_wd [2][4];

    // =====================================================================
    // Controle de tiles
    // =====================================================================
    typedef enum logic [2:0] { R_IDLE, R_REQ, R_WLOAD, R_START, R_RUN } rst_t;
    rst_t         rs;
    logic         got_none, rb;
    logic [15:0]  r_cnt;
    logic [31:0]  r_chunk;
    logic         ras_done, ras_busy;
    logic         rr_valid, rr_ready;
    logic [31:0]  rr_addr;
    logic [2:0]   rr_slot;
    logic         q_v, q_rdy, q_b;
    logic [4:0]   q_x, q_y;
    logic [3:0]   q_cov;
    logic [15:0]  q_st;
    logic [31:0]  q_tri;
    logic [3:0][31:0] q_l1, q_l2, q_z;
    logic [1:0]   q_emit;
    wire          r_rsp = mrsp_valid && mrsp.tag[1:0] == 2'd1;

    krypton_raster #(.TILE(TILE)) u_ras (
        .clk(clk), .rst_n(rst_n), .cfg(cfg),
        .start(rs == R_START), .s_buf(rb), .s_tx(b_tx[rb]), .s_ty(b_ty[rb]), .s_cnt(r_cnt), .s_chunk(r_chunk),
        .busy(ras_busy), .done(ras_done),
        .rd_valid(rr_valid), .rd_ready(rr_ready), .rd_addr(rr_addr), .rd_slot(rr_slot),
        .rsp_valid(r_rsp), .rsp_slot(mrsp.tag[4:2]), .rsp_data(mrsp.rdata),
        .q_valid(q_v), .q_ready(q_rdy), .q_buf(q_b), .q_x(q_x), .q_y(q_y), .q_cov(q_cov), .q_state(q_st),
        .q_tri(q_tri), .q_l1(q_l1), .q_l2(q_l2), .q_z(q_z), .q_emit(q_emit)
    );

    // =====================================================================
    // Early-Z + interlock
    // =====================================================================
    logic             ez_v, ez_rd, ez_b;
    logic [4:0]       ez_x, ez_y;
    logic [3:0]       ez_cov;
    logic [15:0]      ez_st;
    logic [31:0]      ez_tri;
    logic [3:0][31:0] ez_l1, ez_l2, ez_z;
    wire  [AW-1:0]    ez_a   = {ez_y[4:1], ez_x[4:1]};
    wire              ez_hw  = ez_st[3] && !ez_st[14];        // teste de Z antes do shader
    logic [3:0]       ez_pass;
    logic             ez_stall, ez_go;
    logic [1:0]       ez_out [4];                              // fragmentos em voo por pixel
    logic             rop_dr, rop_dw;                          // ROP usa a porta de Z (leitura/escrita)
    logic [QW:0]      fq_n;
    always_comb begin
        ez_stall = 1'b0;
        for (int p = 0; p < 4; p++) begin
            ez_out[p] = tk_n[ez_b][p] - tk_s[ez_b][p];
            if (ez_cov[p] && (ez_out[p] == 2'd3 || (ez_hw && lzp[ez_b][p] && ez_out[p] != 0))) ez_stall = 1'b1;
            ez_pass[p] = ez_cov[p] &&
                (!ez_hw || zcmp(ez_st[2:0], ez_z[p], dclrz[ez_b][p] ? cfg.clear_depth : d_rd[ez_b][p]));
        end
    end
    assign ez_go = ez_v && ez_rd && !ez_stall && !(ez_hw && rop_dw) && (ez_pass == 0 || fq_n < (QW+1)'(QD));
    assign q_rdy = !ez_v || ez_go;
    wire   ez_push = ez_go && (ez_pass != 0);
    // quad cujo Z é lido neste ciclo: o novo, ou o mesmo enquanto estiver parado
    wire          zr_new = q_rdy && q_v;
    wire          zr_b   = zr_new ? q_b : ez_b;
    wire [AW-1:0] zr_a   = zr_new ? {q_y[4:1], q_x[4:1]} : ez_a;
    wire          zr_hw  = zr_new ? (q_st[3] && !q_st[14]) : ez_hw;
    wire [3:0]    zr_cov = zr_new ? q_cov : ez_cov;

    // =====================================================================
    // ROP
    // =====================================================================
    localparam int GW = (NQ > 1) ? $clog2(NQ) : 1;
    localparam int WID_W = $clog2(NW);
    logic [NT-1:0][31:0]  rp_pos, rp_col, rp_dep;          // KR.ROP à espera, do warp rp_w
    logic [NQ-1:0][15:0]  rp_st  [NW], fr_st [NW];         // estado: do KR.ROP / do último KR.FRAG
    logic [WID_W+GW-1:0]  rp_ptr;                          // próximo candidato (warp, quad)
    logic [WID_W-1:0]     rp_w;
    logic [GW-1:0]        rp_q;
    logic                 rp_any;
    // escolha rotativa registrada; o quad que está no estágio 0 não concorre
    logic [NW*NQ-1:0]     pk_req, pk_hi;
    logic                 pk_any;
    logic [WID_W-1:0]     pk_w;
    logic [GW-1:0]        pk_q;
    always_comb begin
        for (int i = 0; i < NW * NQ; i++) begin
            pk_req[i] = (rop_pend[i / NQ][(i % NQ)*4 +: 4] != 0) &&
                        !(rp_any && rp_w == WID_W'(i / NQ) && rp_q == GW'(i % NQ));
            pk_hi[i]  = pk_req[i] && ({WID_W'(i / NQ), GW'(i % NQ)} >= rp_ptr);
        end
        pk_any = |pk_req; pk_w = '0; pk_q = '0;
        for (int i = NW * NQ - 1; i >= 0; i--)
            if ((pk_hi != 0) ? pk_hi[i] : pk_req[i]) begin pk_w = WID_W'(i / NQ); pk_q = GW'(i % NQ); end
    end

    wire [NT-1:0] rp_we = rop_valid ? rop_mask : '0;
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32)) u_rpos (.clk(clk), .we(rp_we), .wa(rop_w), .wd(rop_pos),   .ra(rp_w), .rd(rp_pos));
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32)) u_rcol (.clk(clk), .we(rp_we), .wa(rop_w), .wd(rop_color), .ra(rp_w), .rd(rp_col));
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32)) u_rdep (.clk(clk), .we(rp_we), .wa(rop_w), .wd(rop_depth), .ra(rp_w), .rd(rp_dep));

    // estágio 0: localiza o tile buffer e confere as senhas
    logic [3:0]       o0_pend, o0_m;
    logic [3:0][31:0] o0_pos;
    logic             o0_b, o0_bv, o0_ok, o0_go;
    logic [AW-1:0]    o0_a [4];
    always_comb begin
        logic [31:0] ref_p;
        ref_p = '0; o0_m = '0; o0_b = 1'b0; o0_bv = 1'b0;
        o0_pend = rp_any ? rop_pend[rp_w][{rp_q, 2'b0} +: 4] : 4'b0;
        for (int p = 3; p >= 0; p--) begin
            o0_pos[p] = rp_pos[int'(rp_q) * 4 + p];
            o0_a[p]   = {o0_pos[p][13 + 1 +: 4], o0_pos[p][1 +: 4]};
            o0_m[p]   = o0_pend[p] && o0_pos[p][30] && o0_pos[p][28];
            if (o0_m[p]) ref_p = o0_pos[p];
        end
        for (int b = 0; b < 2; b++)
            if ((b_st[b] == B_RAST || b_st[b] == B_DRAIN) && b_tx[b] == 16'(ref_p[12:TSH]) &&
                b_ty[b] == 16'(ref_p[25:13+TSH])) begin o0_bv = 1'b1; o0_b = b[0]; end
        if (!o0_bv) o0_m = '0;
        o0_ok = 1'b1;
        for (int p = 0; p < 4; p++) if (o0_m[p] && o0_pos[p][27:26] != tk_o[o0_b][p]) o0_ok = 1'b0;
        o0_go = rp_any && o0_ok;
    end
    // estágio 1: lê cor (blending) e Z (late-Z)
    logic [3:0]       o1_m, o1_w;
    logic             o1_b;
    logic [AW-1:0]    o1_a [4];
    logic [3:0][31:0] o1_col, o1_dep;
    logic [15:0]      o1_st;
    logic [3:0]       o1_lz;
    assign o1_lz  = (o1_st[14] && o1_st[3]) ? (o1_m & o1_w) : 4'b0;
    assign rop_dr = |o1_lz;
    // estágio 2: teste, mistura, escrita e liberação
    logic [3:0]       o2_m, o2_w;
    logic             o2_b;
    logic [AW-1:0]    o2_a [4];
    logic [3:0][31:0] o2_col, o2_dep;
    logic [15:0]      o2_st;
    logic [3:0]       o2_cw, o2_dw;
    logic [31:0]      o2_out [4];
    function automatic logic [7:0] bf(input logic [3:0] f, input logic [31:0] s, input logic [31:0] d, input int c);
        case (f)
            4'd0: return 8'd0;
            4'd1: return 8'd255;
            4'd2: return s[c*8 +: 8];
            4'd3: return 8'd255 - s[c*8 +: 8];
            4'd4: return s[31:24];
            4'd5: return 8'd255 - s[31:24];
            4'd6: return d[c*8 +: 8];
            4'd7: return 8'd255 - d[c*8 +: 8];
            4'd8: return d[31:24];
            default: return 8'd255 - d[31:24];
        endcase
    endfunction
    function automatic logic [7:0] mul8(input logic [7:0] a, input logic [7:0] b);
        logic [15:0] p;
        p = a * b + 16'd128;
        return 8'((p + (p >> 8)) >> 8);   // a*b/255 arredondado
    endfunction
    function automatic logic [31:0] blend(input logic [15:0] st, input logic [31:0] s, input logic [31:0] d);
        logic [31:0] o;
        if (!st[5]) return s;
        for (int c = 0; c < 4; c++) begin
            logic [8:0] v;
            v = 9'(mul8(s[c*8 +: 8], bf(st[9:6], s, d, c))) + 9'(mul8(d[c*8 +: 8], bf(st[13:10], s, d, c)));
            o[c*8 +: 8] = v[8] ? 8'd255 : v[7:0];
        end
        return o;
    endfunction


    always_comb begin
        for (int p = 0; p < 4; p++) begin
            logic        pass;
            logic [31:0] dc, dz;
            dc = cclr2[o2_b][p] ? cfg.clear_color : c_rd[o2_b][p];
            dz = dclr2[o2_b][p] ? cfg.clear_depth : d_rd[o2_b][p];
            pass = o2_m[p] && o2_w[p];
            if (o2_st[14] && o2_st[3] && !zcmp(o2_st[2:0], o2_dep[p], dz)) pass = 1'b0;
            o2_cw[p]  = pass && !o2_st[15];
            o2_dw[p]  = pass && o2_st[14] && o2_st[3] && o2_st[4];
            o2_out[p] = blend(o2_st, o2_col[p], dc);
        end
    end
    assign rop_dw = |o2_dw;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rop_pend <= '0; rp_ptr <= '0; rp_any <= 1'b0; rp_w <= '0; rp_q <= '0; o1_m <= '0; o2_m <= '0;
        end else begin
            if (o0_go) rop_pend[rp_w][{rp_q, 2'b0} +: 4] <= '0;
            if (rop_valid) for (int l = 0; l < NT; l++) if (rop_mask[l]) rop_pend[rop_w][l] <= 1'b1;
            // sem a senha: tenta o próximo; sozinho, insiste no mesmo
            if (pk_any) begin rp_w <= pk_w; rp_q <= pk_q; rp_ptr <= {pk_w, pk_q} + 1'b1; end
            rp_any <= pk_any || (rp_any && !o0_go);
            o1_m <= o0_go ? o0_m : '0;
            o2_m <= o1_m;
        end
    end
    always_ff @(posedge clk) begin
        if (rop_valid) begin
            for (int q = 0; q < NQ; q++) if (rop_mask[q*4 +: 4] != 0) rp_st[rop_w][q] <= fr_st[rop_w][q];
        end
        if (o0_go && o0_m != 0) begin
            o1_b <= o0_b; o1_a <= o0_a; o1_st <= rp_st[rp_w][rp_q];
            for (int p = 0; p < 4; p++) begin
                o1_w[p] <= o0_pos[p][29];
                o1_col[p] <= rp_col[int'(rp_q) * 4 + p]; o1_dep[p] <= rp_dep[int'(rp_q) * 4 + p];
            end
        end
        if (o1_m != 0) begin
            o2_b <= o1_b; o2_a <= o1_a; o2_w <= o1_w; o2_col <= o1_col; o2_dep <= o1_dep; o2_st <= o1_st;
        end
    end

    // =====================================================================
    // Movimentador (load/resolve): 4 pixels por ciclo, 2 linhas por passo
    // =====================================================================
    typedef enum logic [2:0] { M_IDLE, M_LREQ, M_LWAIT, M_LPUT, M_RD, M_RDW, M_W0, M_W1 } mst_t;
    mst_t          ms;
    logic          mb, m_depth, m_half;          // buffer; 0 cor / 1 Z; linha 0/1 do par
    logic [3:0]    m_yq;                         // par de linhas
    logic [$clog2(LPR+1)-1:0] m_seg;
    logic [3:0]    m_c;                          // coluna de quads (0..7)
    logic [1:0][511:0] m_line;
    logic [15:0]   m_wout;
    logic          m_rv;
    logic [2:0]    m_rc;
    logic [3:0]    m_rclr;
    wire [AW-1:0]  m_a   = {m_yq, m_seg[0], m_c[2:0]};
    wire [31:0]    m_px  = (32'(b_tx[mb]) << TSH) + 32'(m_seg) * 16;
    wire           m_odd = (ms == M_W1) || ((ms == M_LREQ || ms == M_LWAIT || ms == M_LPUT) && m_half);
    wire [31:0]    m_py  = (32'(b_ty[mb]) << TSH) + {27'b0, m_yq, m_odd};
    wire [31:0]    m_addr = m_depth ? cfg.depth_base + m_py * cfg.depth_pitch + m_px * 4
                                    : cfg.color_base + m_py * cfg.color_pitch + m_px * 4;
    logic [63:0]   m_wmask;
    always_comb for (int i = 0; i < 16; i++) m_wmask[i*4 +: 4] = (m_px + 32'(i) < 32'(cfg.width)) ? 4'hF : 4'h0;
    wire           m_yok  = m_py < 32'(cfg.height);
    wire           m_out  = !m_yok || (m_px >= 32'(cfg.width));     // fora da tela: nada a mover
    wire           m_wr   = (ms == M_W0 || ms == M_W1) && !m_out;
    wire           m_rd   = (ms == M_LREQ) && !m_out;

    always_comb begin
        mreq_valid = 1'b0; mreq = '0;
        if (rr_valid) begin
            mreq_valid = 1'b1; mreq.addr = rr_addr; mreq.tag = {7'd0, rr_slot, 2'd1};
        end else if (m_rd) begin
            mreq_valid = 1'b1; mreq.addr = m_addr; mreq.tag = 12'd3;
        end else if (m_wr) begin
            mreq_valid = 1'b1; mreq.we = 1'b1; mreq.addr = m_addr;
            mreq.wdata = m_line[ms == M_W1]; mreq.wmask = m_wmask;
        end
    end
    assign rr_ready = mreq_ready;
    wire m_go    = !rr_valid && (m_rd || m_wr) && mreq_ready;
    wire m_rsp   = mrsp_valid && mrsp.tag[1:0] == 2'd3;
    wire w_ack   = mrsp_valid && !mrsp.tag[0];
    wire m_wdone = (ms == M_W0 || ms == M_W1) && (m_go || m_out);
    wire m_lastseg = (32'(m_seg) == LPR - 1);
    wire m_lastrow = (m_yq == 4'(TILE / 2 - 1));

    // =====================================================================
    // Multiplexação das portas das memórias
    // =====================================================================
    always_comb begin
        for (int b = 0; b < 2; b++) for (int p = 0; p < 4; p++) begin
            // cor: leitura pelo ROP (blending) ou resolve; escrita pelo ROP ou load
            c_re[b][p] = 1'b0; c_ra[b][p] = o1_a[p];
            if (o1_m[p] && o1_w[p] && o1_b == b[0] && o1_st[5] && !cclr1[b][p]) c_re[b][p] = 1'b1;
            if (ms == M_RD && mb == b[0]) begin c_re[b][p] = !m_depth && !cclrm[b][p]; c_ra[b][p] = m_a; end
            c_we[b][p] = o2_cw[p] && o2_b == b[0]; c_wa[b][p] = o2_a[p]; c_wd[b][p] = o2_out[p];
            // Z: ROP (late-Z) tem prioridade sobre o early-Z
            d_re[b][p] = 1'b0; d_ra[b][p] = zr_a;
            if (rop_dr) begin
                d_re[b][p] = o1_lz[p] && o1_b == b[0]; d_ra[b][p] = o1_a[p];
            end else if ((zr_new || ez_v) && zr_hw && zr_cov[p] && zr_b == b[0]) d_re[b][p] = 1'b1;
            if (ms == M_RD && mb == b[0]) begin d_re[b][p] = m_depth && !dclrm[b][p]; d_ra[b][p] = m_a; end
            d_we[b][p] = 1'b0; d_wa[b][p] = ez_a; d_wd[b][p] = ez_z[p];
            if (ez_go && ez_hw && ez_st[4] && ez_pass[p] && ez_b == b[0]) d_we[b][p] = 1'b1;
            if (o2_dw[p] && o2_b == b[0]) begin d_we[b][p] = 1'b1; d_wa[b][p] = o2_a[p]; d_wd[b][p] = o2_dep[p]; end
            // load: uma linha de 16 pixels entra em 8 ciclos (bancos da linha par ou ímpar)
            if (ms == M_LPUT && mb == b[0] && p[1] == m_half) begin
                if (m_depth) begin
                    d_we[b][p] = 1'b1; d_wa[b][p] = m_a; d_wd[b][p] = m_line[0][(int'(m_c[2:0]) * 2 + (p & 1)) * 32 +: 32];
                end else begin
                    c_we[b][p] = 1'b1; c_wa[b][p] = m_a; c_wd[b][p] = m_line[0][(int'(m_c[2:0]) * 2 + (p & 1)) * 32 +: 32];
                end
            end
        end
    end

    // =====================================================================
    // Fila de quads -> KR.FRAG
    // =====================================================================
    logic [QW-1:0]   fq_hd;
    logic [15:0]     fq_x   [QD], fq_y [QD];
    logic [3:0]      fq_cov [QD];
    logic [31:0]     fq_tri [QD];
    logic [15:0]     fq_st  [QD];
    logic [3:0][1:0] fq_tk  [QD];
    logic [3:0][31:0] fq_l1 [QD], fq_l2 [QD], fq_z [QD];
    logic [4:0]      fq_age;
    wire raster_empty = got_none && (rs == R_IDLE) && !ez_v && b_qp[0] == 0 && b_qp[1] == 0;
    wire raster_done  = raster_empty && (fq_n == 0);
    logic [QW:0]   fr_want;
    logic          fr_full;
    logic [NQ-1:0] fr_take;
    logic [QW:0]   fr_n;
    logic [15:0]   fx16, fy16;
    always_comb begin
        logic [15:0] x, y;
        x = '0; y = '0; fx16 = '0; fy16 = '0;
        fr_take = '0; fr_n = '0;
        for (int q = 0; q < NQ; q++)
            if (&frag_req_mask[q*4 +: 4] && (fr_n < fq_n)) begin fr_take[q] = 1'b1; fr_n = fr_n + 1; end
        fr_want = '0;
        for (int q = 0; q < NQ; q++) if (&frag_req_mask[q*4 +: 4]) fr_want = fr_want + 1;
        // entrega o warp cheio; incompleto só se nada mais vier, se o rasterizador esperar o
        // interlock (que depende destes pixels) ou se a fila envelhecer
        fr_full = (fr_n == fr_want) || raster_empty || (ez_v && ez_stall) || (fq_age >= 5'd24);
        // grupo sem nenhum quad completo (lanes do quad em KR.FRAGs de PCs diferentes): responde
        // "sem fragmento" para que o laço do shader volte a juntá-las, em vez de esperar para sempre
        frag_req_ready = frag_req_valid && ((fr_n != 0 && fr_full) || raster_done || fr_want == 0);
        for (int l = 0; l < NT; l++) begin
            frag_pos[l] = raster_done && fq_n == 0 ? F_DONE : 32'h0;
            frag_l1[l] = '0; frag_l2[l] = '0; frag_z[l] = '0; frag_tri[l] = '0;
        end
        begin
            logic [QW:0] k;
            k = '0;
            for (int q = 0; q < NQ; q++) begin
                logic [QW-1:0] e;
                e = fq_hd + QW'(k);
                if (fr_take[q]) begin
                    for (int p = 0; p < 4; p++) begin
                        fx16 = fq_x[e] + 16'(p & 1);
                        fy16 = fq_y[e] + 16'(p >> 1);
                        x = fx16; y = fy16;
                        frag_pos[q*4+p] = F_VALID | (fq_cov[e][p] ? (F_COV | F_OWN) : 32'h0) |
                                          (32'(fq_tk[e][p]) << 26) | (32'(y[12:0]) << 13) | 32'(x[12:0]);
                        frag_l1[q*4+p]  = fq_l1[e][p];
                        frag_l2[q*4+p]  = fq_l2[e][p];
                        frag_z[q*4+p]   = fq_z[e][p];
                        frag_tri[q*4+p] = fq_tri[e];
                    end
                    k = k + 1;
                end
            end
        end
    end
    assign frag_avail = raster_done || (fq_n >= (QW+1)'(NQ)) ||
                        (fq_n != 0 && (raster_empty || (ez_v && ez_stall) || fq_age >= 5'd24));
    wire [QW:0] fq_pop = (frag_req_valid && frag_req_ready) ? fr_n : '0;

    // =====================================================================
    // Sequencial
    // =====================================================================
`ifndef SYNTHESIS
    logic [31:0] pf_ilock, pf_ezfull, pf_wait_buf, pf_rop, pf_zkill;
    always_ff @(posedge clk) begin
        if (!rst_n) begin pf_ilock <= 0; pf_ezfull <= 0; pf_wait_buf <= 0; pf_rop <= 0; pf_zkill <= 0; end
        else begin
            if (ez_v && ez_stall) pf_ilock <= pf_ilock + 1;
            if (ez_v && !ez_stall && !ez_go) pf_ezfull <= pf_ezfull + 1;
            if (ez_go && ez_pass == 0) pf_zkill <= pf_zkill + 1;
            if (rs == R_IDLE && !got_none && active && b_st[0] != B_FREE && b_st[1] != B_FREE) pf_wait_buf <= pf_wait_buf + 1;
            if (o1_m != 0) pf_rop <= pf_rop + 1;
        end
    end
    final if ($test$plusargs("krperf"))
        $display("perf pix: interlock=%0d fila_cheia=%0d espera_buffer=%0d rop_ocupado=%0d quads=%0d quads_ocultos=%0d",
                 pf_ilock, pf_ezfull, pf_wait_buf, pf_rop, perf_quads, pf_zkill);
    logic [31:0] dbg_cyc;
    always_ff @(posedge clk) begin
        dbg_cyc <= dbg_cyc + 1;
        if ($test$plusargs("krdbg") && dbg_cyc[16:0] == 0 && dbg_cyc != 0)
            $display("   pix rs=%0d ms=%0d b0=%0d/%0d infl=%0d qp=%0d b1=%0d/%0d infl=%0d qp=%0d fq_n=%0d ez_v=%0d stall=%0d got_none=%0d rop_any=%0d rop_ok=%0d mwout=%0d frag_req=%0d mask=%h",
                     rs, ms, b_st[0], b_tx[0], b_infl[0], b_qp[0], b_st[1], b_tx[1], b_infl[1], b_qp[1], fq_n, ez_v, ez_stall,
                     got_none, rp_any, o0_ok, m_wout, frag_req_valid, frag_req_mask);
    end
`endif

    assign tile_req = (rs == R_REQ);
    assign idle = raster_done && b_st[0] == B_FREE && b_st[1] == B_FREE && ms == M_IDLE && m_wout == 0 &&
                  rop_pend == 0 && o1_m == 0 && o2_m == 0;

    function automatic logic drained(input int b);
        return b_st[b] == B_DRAIN && b_infl[b] == 0 && b_qp[b] == 0;
    endfunction

    // dados sem reset
    always_ff @(posedge clk) begin
        if (zr_new) begin
            ez_b <= q_b; ez_x <= q_x; ez_y <= q_y; ez_cov <= q_cov; ez_st <= q_st; ez_tri <= q_tri;
            ez_l1 <= q_l1; ez_l2 <= q_l2; ez_z <= q_z;
        end
        if (ez_push) begin
            automatic logic [QW-1:0] e = fq_hd + QW'(fq_n);
            fq_x[e] <= 16'((32'(b_tx[ez_b]) << TSH) + 32'(ez_x)); fq_y[e] <= 16'((32'(b_ty[ez_b]) << TSH) + 32'(ez_y));
            fq_cov[e] <= ez_pass; fq_tri[e] <= ez_tri; fq_st[e] <= ez_st;
            for (int p = 0; p < 4; p++) fq_tk[e][p] <= tk_n[ez_b][p];
            fq_l1[e] <= ez_l1; fq_l2[e] <= ez_l2; fq_z[e] <= ez_z;
        end
        if (frag_req_valid && frag_req_ready) begin
            automatic logic [QW-1:0] e = fq_hd;
            for (int q = 0; q < NQ; q++) if (fr_take[q]) begin fr_st[frag_req_w][q] <= fq_st[e]; e = e + 1'b1; end
        end
        if (ms == M_LWAIT && m_rsp) m_line[0] <= mrsp.rdata;
        if (m_rv)
            for (int p = 0; p < 4; p++)
                m_line[p >> 1][(int'(m_rc) * 2 + (p & 1)) * 32 +: 32] <=
                    m_rclr[p] ? (m_depth ? cfg.clear_depth : cfg.clear_color) : (m_depth ? d_rd[mb][p] : c_rd[mb][p]);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_IDLE; got_none <= 1'b0; rb <= 1'b0; ez_v <= 1'b0; ez_rd <= 1'b0; fq_n <= '0; fq_hd <= '0; fq_age <= '0;
            ms <= M_IDLE; m_wout <= '0; m_rv <= 1'b0;
            for (int b = 0; b < 2; b++) begin b_st[b] <= B_FREE; b_infl[b] <= '0; b_qp[b] <= '0; end
            perf_quads <= '0; perf_pixels <= '0;
        end else begin
            // ---------------- tiles ----------------
            case (rs)
                R_IDLE: begin
                    if (!active) got_none <= 1'b0;
                    else if (!got_none && (b_st[0] == B_FREE || b_st[1] == B_FREE)) begin
                        rb <= (b_st[0] == B_FREE) ? 1'b0 : 1'b1;
                        rs <= R_REQ;
                    end
                end
                R_REQ: if (tile_gnt) begin
                    if (tile_none) begin
                        got_none <= 1'b1; rs <= R_IDLE;
                    end else begin
                        b_tx[rb] <= tile_x; b_ty[rb] <= tile_y;
                        r_cnt <= tile_cnt;
                        r_chunk <= cfg.bin_base + (32'(tile_id) << 6);
                        if (!cfg.flags[RT_CLEAR_COLOR] || (!cfg.flags[RT_CLEAR_DEPTH] && cfg.depth_base != 0)) begin
                            b_st[rb] <= B_LOAD; rs <= R_WLOAD;
                        end else begin
                            b_st[rb] <= B_RAST; rs <= R_START;
                        end
                    end
                end
                R_WLOAD: if (b_st[rb] == B_RAST) rs <= R_START;
                R_START: rs <= R_RUN;
                R_RUN: if (ras_done) begin b_st[rb] <= B_DRAIN; rs <= R_IDLE; end
                default: rs <= R_IDLE;
            endcase

            // ---------------- early-Z ----------------
            if (q_rdy) ez_v <= q_v;
            ez_rd <= !(rop_dr && zr_hw);
            for (int b = 0; b < 2; b++)
                b_qp[b] <= b_qp[b] + (q_emit[b] ? 16'd1 : 16'd0) - ((ez_go && ez_b == b[0]) ? 16'd1 : 16'd0);
            if (ez_push) perf_quads <= perf_quads + 1;

            // ---------------- fila ----------------
            fq_n   <= fq_n + (ez_push ? 1 : 0) - fq_pop;
            fq_hd  <= fq_hd + QW'(fq_pop);
            fq_age <= (fq_pop != 0 || fq_n == 0) ? 5'd0 : (fq_age == 5'd31) ? fq_age : fq_age + 5'd1;

            // ---------------- senhas, fast-clear e fragmentos em voo ----------------
            begin
                logic [2:0] inc, dec, pix;
                inc = '0; dec = '0; pix = '0;
                for (int p = 0; p < 4; p++) begin
                    if (ez_go && ez_pass[p]) inc = inc + 1;
                    if (o2_m[p]) dec = dec + 1;
                    if (o2_m[p] && (o2_cw[p] || o2_dw[p])) pix = pix + 1;
                end
                for (int b = 0; b < 2; b++)
                    b_infl[b] <= b_infl[b] + ((ez_go && ez_b == b[0]) ? 16'(inc) : 16'd0)
                                           - ((o2_b == b[0]) ? 16'(dec) : 16'd0);
                perf_pixels <= perf_pixels + 32'(pix);
            end

            // ---------------- movimentador ----------------
            m_wout <= m_wout + ((m_go && m_wr) ? 16'd1 : 16'd0) - (w_ack ? 16'd1 : 16'd0);
            m_rv <= (ms == M_RD); m_rc <= m_c[2:0];
            for (int p = 0; p < 4; p++) m_rclr[p] <= m_depth ? dclrm[mb][p] : cclrm[mb][p];
            case (ms)
                M_IDLE: begin
                    m_yq <= '0; m_seg <= '0; m_c <= '0; m_half <= 1'b0;
                    if (b_st[0] == B_LOAD || b_st[1] == B_LOAD) begin
                        mb <= (b_st[0] == B_LOAD) ? 1'b0 : 1'b1;
                        m_depth <= cfg.flags[RT_CLEAR_COLOR];   // pula a cor se ela for limpa
                        ms <= M_LREQ;
                    end else if (drained(0) || drained(1)) begin
                        logic bb;
                        bb = drained(0) ? 1'b0 : 1'b1;
                        mb <= bb;
                        m_depth <= cfg.flags[RT_NO_COLOR];
                        if (cfg.flags[RT_NO_COLOR] && !cfg.flags[RT_STORE_DEPTH]) b_st[bb] <= B_FREE;
                        else begin b_st[bb] <= B_RESOLVE; ms <= M_RD; end
                    end
                end
                // ---- load ----
                M_LREQ: if (m_go) ms <= M_LWAIT;
                        else if (m_out) begin m_c <= 4'd7; ms <= M_LPUT; end
                M_LWAIT: if (m_rsp) begin m_c <= '0; ms <= M_LPUT; end
                M_LPUT: if (m_c == 4'd7) begin
                    m_c <= '0; ms <= M_LREQ; m_half <= !m_half;
                    if (m_half) begin
                        if (!m_lastseg) m_seg <= m_seg + 1'b1;
                        else begin
                            m_seg <= '0;
                            if (!m_lastrow) m_yq <= m_yq + 4'd1;
                            else begin
                                m_yq <= '0;
                                if (!m_depth && !cfg.flags[RT_CLEAR_DEPTH] && cfg.depth_base != 0) m_depth <= 1'b1;
                                else begin b_st[mb] <= B_RAST; ms <= M_IDLE; end
                            end
                        end
                    end
                end else m_c <= m_c + 4'd1;
                // ---- resolve ----
                M_RD: if (m_c == 4'd7) begin m_c <= '0; ms <= M_RDW; end else m_c <= m_c + 4'd1;
                M_RDW: ms <= M_W0;
                M_W0: if (m_wdone) ms <= M_W1;
                M_W1: if (m_wdone) begin
                    ms <= M_RD;
                    if (!m_lastseg) m_seg <= m_seg + 1'b1;
                    else begin
                        m_seg <= '0;
                        if (!m_lastrow) m_yq <= m_yq + 4'd1;
                        else begin
                            m_yq <= '0;
                            if (!m_depth && cfg.flags[RT_STORE_DEPTH]) m_depth <= 1'b1;
                            else begin b_st[mb] <= B_FREE; ms <= M_IDLE; end
                        end
                    end
                end
                default: ms <= M_IDLE;
            endcase
        end
    end

    for (genvar b = 0; b < 2; b++) begin : g_buf
        for (genvar p = 0; p < 4; p++) begin : g_bk
            krypton_ram_1r1w #(.DEPTH(TQ), .W(32), .WE_W(32)) u_col (.clk(clk), .re(c_re[b][p]), .ra(c_ra[b][p]),
                .rd(c_rd[b][p]), .we(c_we[b][p]), .wa(c_wa[b][p]), .wd(c_wd[b][p]));
            krypton_tile_tags #(.TQ(TQ)) u_tags (
                .clk(clk), .rst_n(rst_n), .start(rs == R_REQ && tile_gnt && !tile_none && rb == b[0]),
                .clr_c(cfg.flags[RT_CLEAR_COLOR]), .clr_d(cfg.flags[RT_CLEAR_DEPTH] || cfg.depth_base == 0),
                .ez_a(ez_a), .ez_inc(ez_go && ez_pass[p] && ez_b == b[0]), .ez_late(!ez_hw && ez_st[3]),
                .ez_n(tk_n[b][p]), .ez_s(tk_s[b][p]), .ez_lz(lzp[b][p]), .ez_d(dclrz[b][p]),
                .o0_a(o0_a[p]), .o0_s(tk_o[b][p]), .o1_a(o1_a[p]), .o1_c(cclr1[b][p]),
                .o2_a(o2_a[p]), .o2_inc(o2_m[p] && o2_b == b[0]), .o2_c(cclr2[b][p]), .o2_d(dclr2[b][p]),
                .m_a(m_a), .m_c(cclrm[b][p]), .m_d(dclrm[b][p]),
                .c_we(c_we[b][p]), .c_wa(c_wa[b][p]), .d_we(d_we[b][p]), .d_wa(d_wa[b][p]));
            krypton_ram_1r1w #(.DEPTH(TQ), .W(32), .WE_W(32)) u_dep (.clk(clk), .re(d_re[b][p]), .ra(d_ra[b][p]),
                .rd(d_rd[b][p]), .we(d_we[b][p]), .wa(d_wa[b][p]), .wd(d_wd[b][p]));
        end
    end

endmodule

/**
 * Estado de cada pixel de um banco do tile buffer: senhas de ordem (próxima a emitir / atendida),
 * fragmento late-Z em voo e marcas de "ainda com o valor de limpeza" (fast clear).
 */
module krypton_tile_tags #(
    parameter int TQ = 256,
    parameter int AW = $clog2(TQ)
)(
    input  wire           clk,
    input  wire           rst_n,
    input  wire           start, clr_c, clr_d,      // novo tile neste buffer
    input  wire  [AW-1:0] ez_a,
    input  wire           ez_inc, ez_late,          // emite uma senha (fragmento late-Z?)
    output logic [1:0]    ez_n, ez_s,
    output logic          ez_lz, ez_d,
    input  wire  [AW-1:0] o0_a, o1_a, o2_a, m_a,
    output logic [1:0]    o0_s,
    output logic          o1_c, o2_c, o2_d, m_c, m_d,
    input  wire           o2_inc,                   // atende uma senha
    input  wire           c_we, d_we,               // pixel escrito: deixa de estar limpo
    input  wire  [AW-1:0] c_wa, d_wa
);
    logic [1:0] tn [TQ], ts [TQ];
    logic       lz [TQ];
    logic [TQ-1:0] cc, dc;
    assign ez_n = tn[ez_a]; assign ez_s = ts[ez_a]; assign ez_lz = lz[ez_a]; assign ez_d = dc[ez_a];
    assign o0_s = ts[o0_a]; assign o1_c = cc[o1_a];
    assign o2_c = cc[o2_a]; assign o2_d = dc[o2_a];
    assign m_c  = cc[m_a];  assign m_d  = dc[m_a];
    wire [1:0] o2_s = ts[o2_a];
    // Um clock gate por linha de 16 pixels: a escrita é um XOR com os bits que mudam, para que a
    // síntese não troque a habilitação da linha por uma por bit (que ficaria sem clock gating).
    wire [1:0] tn_x = ez_n ^ (ez_n + 2'd1), ts_x = o2_s ^ (o2_s + 2'd1);
    wire       lz_x = ez_late ? !ez_lz : (ez_n == ez_s) && ez_lz;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) for (int i = 0; i < TQ; i++) begin tn[i] <= '0; ts[i] <= '0; lz[i] <= 1'b0; end
        else
            for (int r = 0; r < TQ / 16; r++) begin
                if (ez_inc && ez_a[AW-1:4] == (AW-4)'(r))
                    for (int i = 0; i < 16; i++) begin
                        tn[r*16 + i] <= tn[r*16 + i] ^ ({2{ez_a[3:0] == 4'(i)}} & tn_x);
                        lz[r*16 + i] <= lz[r*16 + i] ^ (ez_a[3:0] == 4'(i) && lz_x);
                    end
                if (o2_inc && o2_a[AW-1:4] == (AW-4)'(r))
                    for (int i = 0; i < 16; i++) ts[r*16 + i] <= ts[r*16 + i] ^ ({2{o2_a[3:0] == 4'(i)}} & ts_x);
            end
    end
    always_ff @(posedge clk)
        for (int r = 0; r < TQ / 16; r++) begin
            if (start || (c_we && c_wa[AW-1:4] == (AW-4)'(r)))
                cc[r*16 +: 16] <= start ? {16{clr_c}} : cc[r*16 +: 16] & ~(16'd1 << c_wa[3:0]);
            if (start || (d_we && d_wa[AW-1:4] == (AW-4)'(r)))
                dc[r*16 +: 16] <= start ? {16{clr_d}} : dc[r*16 +: 16] & ~(16'd1 << d_wa[3:0]);
        end
endmodule
