`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_pixel
 * @brief Backend de pixels de um SM: rasterizador + tile buffers + ROP.
 *
 *  Rasterizador (1 quad 2x2 por ciclo)
 *   - pede um tile ao frontend, percorre a lista de triângulos do tile (bins),
 *     faz o setup (equações de aresta em ponto fixo 24.8, regra top-left) e
 *     varre os quads do retângulo envolvente dentro do tile;
 *   - por pixel: baricêntricas lineares l1,l2 (float) e z = z0 + l1*dz1 + l2*dz2;
 *   - early-Z no tile buffer (quando o estado não é late-Z);
 *   - interlock: um quad só sai se nenhum de seus pixels tiver fragmento em voo
 *     (garante a ordem das primitivas por pixel mesmo com vários warps);
 *   - quads com pixels cobertos vão para a fila de fragmentos (KR.FRAG).
 *  Tile buffers: dois (raster de um tile enquanto o outro drena/resolve), cor
 *  RGBA8 + Z float + estado do ROP por pixel, com fast-clear por bit.
 *  ROP (1 pixel por ciclo): late-Z opcional, blending, escrita de cor/Z e
 *  liberação do interlock.
 *  Resolve: grava as linhas do tile no framebuffer (e Z, se pedido).
 */
module krypton_pixel
    import krypton_pkg::*;
    import krypton_fp_pkg::*;
#(
    parameter int NT   = 8,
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
    input  wire  [15:0]          tile_cnt,
    input  wire                  tile_none,
    output logic                 idle,

    // fragmentos para o núcleo
    input  wire                  frag_req_valid,
    input  wire  [NT-1:0]        frag_req_mask,
    output logic                 frag_req_ready,
    output logic [NT-1:0][31:0]  frag_pos,
    output logic [NT-1:0][31:0]  frag_l1,
    output logic [NT-1:0][31:0]  frag_l2,
    output logic [NT-1:0][31:0]  frag_z,
    output logic [NT-1:0][31:0]  frag_tri,

    // ROP
    input  wire                  rop_valid,
    output logic                 rop_ready,
    input  wire  [NT-1:0]        rop_mask,
    input  wire  [NT-1:0][31:0]  rop_pos,
    input  wire  [NT-1:0][31:0]  rop_color,
    input  wire  [NT-1:0][31:0]  rop_depth,
    input  wire                  rop_has_depth,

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
    localparam int TP  = TILE * TILE;
    localparam int PW  = $clog2(TP);
    localparam int LPR = TILE * 4 / 64;          // linhas de 64 B por linha do tile
    localparam int NQ  = NT / 4;                 // quads por warp
    localparam int QW  = $clog2(QD);

    localparam logic [31:0] F_VALID = 32'h4000_0000, F_COV = 32'h2000_0000, F_OWN = 32'h1000_0000,
                            F_DONE  = 32'h8000_0000;

    // =====================================================================
    // Tile buffers
    // =====================================================================
    typedef enum logic [2:0] { B_FREE, B_LOAD, B_RAST, B_DRAIN, B_RESOLVE } bst_t;
    bst_t          b_st   [2];
    logic [15:0]   b_tx   [2], b_ty [2];
    logic [15:0]   b_infl [2];
    logic [31:0]   colr   [2][TP];
    logic [31:0]   dep    [2][TP];
    logic [15:0]   pst    [2][TP];
    logic [TP-1:0] busy   [2];
    logic [TP-1:0] cclr   [2], dclr [2];     // pixel ainda com o valor de limpeza

    function automatic logic [31:0] rd_color(input int b, input int i);
        return cclr[b][i] ? cfg.clear_color : colr[b][i];
    endfunction
    function automatic logic [31:0] rd_depth(input int b, input int i);
        return dclr[b][i] ? cfg.clear_depth : dep[b][i];
    endfunction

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
    // Rasterizador: controle de tiles e triângulos
    // =====================================================================
    typedef enum logic [3:0] {
        R_IDLE, R_REQ, R_WLOAD, R_NEXT, R_CHUNK, R_CHUNKW, R_TRI, R_TRIW, R_SETUP, R_SCAN, R_END
    } rst_t;
    rst_t          rs;
    logic          got_none;
    logic          rb;                  // buffer em rasterização
    logic [15:0]   r_cnt, r_k;
    logic [31:0]   r_chunk_addr;
    logic [511:0]  r_chunk;
    logic [511:0]  r_tri;
    logic [31:0]   r_tri_addr;

    // setup
    logic signed [63:0] eA [3], eB [3];      // coeficientes normalizados (pixel = 256)
    logic signed [63:0] eRow [3], eCur [3];  // valor (normalizado) no centro do pixel 0 do quad
    logic signed [63:0] rRow [3], rCur [3];  // valor bruto (para as baricêntricas)
    logic signed [63:0] rA [3], rB [3];
    logic [2:0]         eBias;
    logic [15:0]        qx0, qx1, qy1, qx, qy;
    logic [31:0]        t_inv, t_z0, t_dz1, t_dz2;
    logic [15:0]        t_state;

    // ---------------------------------------------------------------------
    // Cálculo do setup (combinacional sobre r_tri)
    // ---------------------------------------------------------------------
    function automatic logic signed [63:0] sx(input logic [31:0] v); return {{32{v[31]}}, v}; endfunction
    logic signed [63:0] vx [3], vy [3];
    logic signed [63:0] s_area;
    logic signed [63:0] s_A [3], s_B [3], s_E [3];
    logic               s_neg, s_skip;
    logic [15:0]        s_px0, s_px1, s_py0, s_py1;
    always_comb begin
        logic signed [63:0] mnx, mxx, mny, mxy, px, py, tx0, ty0, tx1, ty1, wlim, hlim;
        for (int i = 0; i < 3; i++) begin
            vx[i] = sx(r_tri[(2*i)*32 +: 32]);
            vy[i] = sx(r_tri[(2*i+1)*32 +: 32]);
        end
        s_area = (vx[1] - vx[0]) * (vy[2] - vy[0]) - (vy[1] - vy[0]) * (vx[2] - vx[0]);
        s_neg  = s_area < 0;
        // arestas: e0 = (v1->v2), e1 = (v2->v0), e2 = (v0->v1)
        for (int e = 0; e < 3; e++) begin
            int a, b;
            a = (e + 1) % 3; b = (e + 2) % 3;
            s_A[e] = vy[a] - vy[b];
            s_B[e] = vx[b] - vx[a];
        end
        // retângulo envolvente em pixels, recortado ao tile e à tela
        mnx = vx[0]; mxx = vx[0]; mny = vy[0]; mxy = vy[0];
        for (int i = 1; i < 3; i++) begin
            if (vx[i] < mnx) mnx = vx[i];
            if (vx[i] > mxx) mxx = vx[i];
            if (vy[i] < mny) mny = vy[i];
            if (vy[i] > mxy) mxy = vy[i];
        end
        mnx = mnx >>> 8; mxx = mxx >>> 8; mny = mny >>> 8; mxy = mxy >>> 8;
        tx0 = 64'(b_tx[rb]) << TSH; ty0 = 64'(b_ty[rb]) << TSH;
        tx1 = tx0 + TILE - 1;       ty1 = ty0 + TILE - 1;
        wlim = 64'(cfg.width) - 1;  hlim = 64'(cfg.height) - 1;
        if (tx1 > wlim) tx1 = wlim;
        if (ty1 > hlim) ty1 = hlim;
        if (mnx < tx0) mnx = tx0;
        if (mny < ty0) mny = ty0;
        if (mxx > tx1) mxx = tx1;
        if (mxy > ty1) mxy = ty1;
        s_skip = (s_area == 0) || (mnx > mxx) || (mny > mxy) || r_tri[10*32 + 16];
        s_px0 = 16'(mnx) & ~16'd1; s_px1 = 16'(mxx);
        s_py0 = 16'(mny) & ~16'd1; s_py1 = 16'(mxy);
        px = (64'(s_px0) << 8) + 128;
        py = (64'(s_py0) << 8) + 128;
        for (int e = 0; e < 3; e++) begin
            int a;
            a = (e + 1) % 3;
            s_E[e] = s_A[e] * (px - vx[a]) + s_B[e] * (py - vy[a]);
        end
    end

    // =====================================================================
    // Varredura: avalia o quad corrente
    // =====================================================================
    logic [3:0]         sc_cov;
    logic signed [63:0] sc_r1 [4], sc_r2 [4];   // E20 e E01 brutos por pixel
    always_comb begin
        for (int p = 0; p < 4; p++) begin
            logic        ok;
            logic [15:0] x, y;
            x = qx + 16'(p & 1);
            y = qy + 16'(p >> 1);
            ok = (x <= qx1) && (y <= qy1);
            for (int e = 0; e < 3; e++) begin
                logic signed [63:0] v;
                v = eCur[e] + ((p & 1) ? eA[e] : 64'sd0) + ((p >> 1) ? eB[e] : 64'sd0);
                if (v < (eBias[e] ? 64'sd1 : 64'sd0)) ok = 1'b0;   // regra top-left
            end
            sc_cov[p] = ok;
            sc_r1[p] = rCur[1] + ((p & 1) ? rA[1] : 64'sd0) + ((p >> 1) ? rB[1] : 64'sd0);
            sc_r2[p] = rCur[2] + ((p & 1) ? rA[2] : 64'sd0) + ((p >> 1) ? rB[2] : 64'sd0);
        end
    end

    // =====================================================================
    // Pipeline do quad: Q1 (registrado) -> Q2 (interp., Z, interlock) -> fila
    // =====================================================================
    logic               q1_v;
    logic               q1_b;
    logic [15:0]        q1_x, q1_y;
    logic [3:0]         q1_cov;
    logic signed [63:0] q1_r1 [4], q1_r2 [4];
    logic [31:0]        q1_tri, q1_inv, q1_z0, q1_dz1, q1_dz2;
    logic [15:0]        q1_st;

    // interpolação
    logic [31:0] q2_l1 [4], q2_l2 [4], q2_z [4];
    logic [3:0]  q2_cov;
    logic        q2_stall, q2_go;
    logic [PW-1:0] q2_idx [4];
    always_comb begin
        q2_stall = 1'b0;
        for (int p = 0; p < 4; p++) begin
            logic [31:0] f1, f2, z;
            logic [15:0] x, y;
            f1 = fp_from_int64(q1_r1[p], 1'b1, RM_RNE);
            f2 = fp_from_int64(q1_r2[p], 1'b1, RM_RNE);
            q2_l1[p] = fp_mul(f1, q1_inv, RM_RNE);
            q2_l2[p] = fp_mul(f2, q1_inv, RM_RNE);
            z = fp_fma(q2_l1[p], q1_dz1, q1_z0, RM_RNE);
            z = fp_fma(q2_l2[p], q1_dz2, z, RM_RNE);
            // recorte de profundidade a [0, 1]
            if (fp_is_nan(z) || z[31]) z = 32'h0;
            else if (fp_lt(FP_ONE, z)) z = FP_ONE;
            q2_z[p] = z;
            x = q1_x + 16'(p & 1);
            y = q1_y + 16'(p >> 1);
            q2_idx[p] = PW'({y[TSH-1:0], x[TSH-1:0]});
            if (q1_cov[p] && busy[q1_b][q2_idx[p]]) q2_stall = 1'b1;
            // early-Z
            q2_cov[p] = q1_cov[p];
            if (q1_st[3] && !q1_st[14] && q1_cov[p])
                q2_cov[p] = zcmp(q1_st[2:0], z, rd_depth(int'(q1_b), int'(q2_idx[p])));
        end
    end

    // fila de quads
    logic [QW:0]     fq_n;
    logic [QW-1:0]   fq_hd;
    logic [15:0]     fq_x   [QD], fq_y [QD];
    logic [3:0]      fq_cov [QD];
    logic [31:0]     fq_tri [QD];
    logic [31:0]     fq_l1  [QD][4], fq_l2 [QD][4], fq_z [QD][4];

    assign q2_go = q1_v && !q2_stall && (q2_cov == 0 || fq_n < (QW+1)'(QD));
    wire   q1_free = !q1_v || q2_go;

    // =====================================================================
    // Movimentador (load/resolve) e porta de memória
    // =====================================================================
    typedef enum logic [2:0] { M_IDLE, M_LOAD, M_LOADW, M_RES } mst_t;
    mst_t          ms;
    logic          mb;                  // buffer em movimento
    logic          m_depth;             // fase: 0 cor, 1 Z
    logic [15:0]   m_row;
    logic [7:0]    m_seg;
    logic [15:0]   m_wout;              // escritas sem confirmação

    wire [31:0] m_px  = (32'(b_tx[mb]) << TSH) + 32'(m_seg) * 16;
    wire [31:0] m_py  = (32'(b_ty[mb]) << TSH) + 32'(m_row);
    wire [31:0] m_addr = m_depth ? cfg.depth_base + m_py * cfg.depth_pitch + m_px * 4
                                 : cfg.color_base + m_py * cfg.color_pitch + m_px * 4;
    logic [511:0] m_wdata;
    logic [63:0]  m_wmask;
    always_comb begin
        for (int i = 0; i < 16; i++) begin
            int pi;
            pi = int'(m_row) * TILE + int'(m_seg) * 16 + i;
            m_wdata[i*32 +: 32] = m_depth ? rd_depth(int'(mb), pi) : rd_color(int'(mb), pi);
            m_wmask[i*4 +: 4]   = (m_px + 32'(i) < 32'(cfg.width)) ? 4'hF : 4'h0;
        end
    end

    // pedidos do rasterizador
    wire r_rd = (rs == R_CHUNK) || (rs == R_TRI);
    wire [31:0] r_rd_addr = (rs == R_CHUNK) ? r_chunk_addr : r_tri_addr;
    wire m_rd = (ms == M_LOAD);
    wire m_wr = (ms == M_RES);

    always_comb begin
        mreq_valid = 1'b0; mreq = '0;
        if (r_rd) begin
            mreq_valid = 1'b1; mreq.addr = r_rd_addr; mreq.tag = 12'd1;
        end else if (m_rd) begin
            mreq_valid = 1'b1; mreq.addr = m_addr; mreq.tag = 12'd3;
        end else if (m_wr) begin
            mreq_valid = 1'b1; mreq.we = 1'b1; mreq.addr = m_addr;
            mreq.wdata = m_wdata; mreq.wmask = m_wmask; mreq.tag = 12'd0;
        end
    end
    wire r_rd_go = r_rd && mreq_ready;
    wire m_go    = !r_rd && (m_rd || m_wr) && mreq_ready;
    wire r_rsp   = mrsp_valid && mrsp.tag[1:0] == 2'd1;
    wire m_rsp   = mrsp_valid && mrsp.tag[1:0] == 2'd3;
    wire w_ack   = mrsp_valid && !mrsp.tag[0];

    // número de segmentos por linha do tile e linhas válidas
    wire [15:0] m_rows = ((32'(b_ty[mb]) << TSH) + TILE > 32'(cfg.height)) ?
                         16'(32'(cfg.height) - (32'(b_ty[mb]) << TSH)) : 16'(TILE);
    wire m_last_seg = (m_seg == 8'(LPR - 1));
    wire m_last_row = (m_row + 1 >= m_rows);

    // =====================================================================
    // ROP
    // =====================================================================
    logic                 rp_act;
    logic [NT-1:0]        rp_pend;
    logic [NT-1:0][31:0]  rp_pos, rp_col, rp_dep;
    logic                 rp_hasd;
    logic [$clog2(NT)-1:0] rp_l;
    always_comb begin
        rp_l = '0;
        for (int l = NT - 1; l >= 0; l--) if (rp_pend[l]) rp_l = l[$clog2(NT)-1:0];
    end
    assign rop_ready = !rp_act;

    // pixel do ROP
    wire [31:0] rpv = rp_pos[rp_l];
    wire [15:0] rpx = {2'b0, rpv[13:0]};
    wire [15:0] rpy = {2'b0, rpv[27:14]};
    logic       rp_bv;
    logic       rp_b;
    always_comb begin
        rp_bv = 1'b0; rp_b = 1'b0;
        for (int b = 0; b < 2; b++)
            if ((b_st[b] == B_RAST || b_st[b] == B_DRAIN) && b_tx[b] == (rpx >> TSH) && b_ty[b] == (rpy >> TSH)) begin
                rp_bv = 1'b1; rp_b = b[0];
            end
    end
    wire [PW-1:0] rp_idx = PW'({rpy[TSH-1:0], rpx[TSH-1:0]});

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

    // =====================================================================
    // Resposta de fragmentos
    // =====================================================================
    wire raster_done = got_none && (rs == R_IDLE) && !q1_v && (fq_n == 0);
    logic [NQ-1:0] fr_take;
    logic [QW:0]   fr_n;
    logic [15:0]   fx16, fy16;
    always_comb begin
        logic [15:0] x, y;
        x = '0; y = '0; fx16 = '0; fy16 = '0;
        fr_take = '0; fr_n = '0;
        for (int q = 0; q < NQ; q++)
            if (&frag_req_mask[q*4 +: 4] && (fr_n < fq_n)) begin fr_take[q] = 1'b1; fr_n = fr_n + 1; end
        frag_req_ready = frag_req_valid && ((fr_n != 0) || raster_done);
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
                                          (32'(y[13:0]) << 14) | 32'(x[13:0]);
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
    wire [QW:0] fq_pop = (frag_req_valid && frag_req_ready) ? fr_n : '0;

    // =====================================================================
    // Sequencial
    // =====================================================================
`ifndef SYNTHESIS
    logic [31:0] pf_scan, pf_q2stall, pf_q1full, pf_fetch, pf_setup, pf_wait_buf, pf_rop;
    always_ff @(posedge clk) begin
        if (!rst_n) begin pf_scan <= 0; pf_q2stall <= 0; pf_q1full <= 0; pf_fetch <= 0; pf_setup <= 0; pf_wait_buf <= 0; pf_rop <= 0; end
        else begin
            if (rs == R_SCAN && q1_free) pf_scan <= pf_scan + 1;
            if (rs == R_SCAN && !q1_free) pf_q1full <= pf_q1full + 1;
            if (q1_v && q2_stall) pf_q2stall <= pf_q2stall + 1;
            if (rs == R_CHUNK || rs == R_CHUNKW || rs == R_TRI || rs == R_TRIW) pf_fetch <= pf_fetch + 1;
            if (rs == R_SETUP || rs == R_NEXT) pf_setup <= pf_setup + 1;
            if (rs == R_IDLE && !got_none && active && b_st[0] != B_FREE && b_st[1] != B_FREE) pf_wait_buf <= pf_wait_buf + 1;
            if (rp_act) pf_rop <= pf_rop + 1;
        end
    end
    final if ($test$plusargs("krperf"))
        $display("perf pix: varredura=%0d q1_cheio=%0d q2_interlock=%0d busca_tri=%0d setup=%0d espera_buffer=%0d rop_ocupado=%0d quads=%0d",
                 pf_scan, pf_q1full, pf_q2stall, pf_fetch, pf_setup, pf_wait_buf, pf_rop, perf_quads);
    logic [31:0] dbg_cyc;
    always_ff @(posedge clk) begin
        dbg_cyc <= dbg_cyc + 1;
        if ($test$plusargs("krdbg") && dbg_cyc[16:0] == 0 && dbg_cyc != 0)
            $display("   pix rs=%0d ms=%0d b0=%0d/%0d infl=%0d b1=%0d/%0d infl=%0d fq_n=%0d q1_v=%0d q2_stall=%0d got_none=%0d rp_act=%0d rp_pend=%h k=%0d/%0d mwout=%0d frag_req=%0d mask=%h",
                     rs, ms, b_st[0], b_tx[0], b_infl[0], b_st[1], b_tx[1], b_infl[1], fq_n, q1_v, q2_stall,
                     got_none, rp_act, rp_pend, r_k, r_cnt, m_wout, frag_req_valid, frag_req_mask);
    end
`endif

    assign tile_req = (rs == R_REQ);
    assign idle = got_none && (rs == R_IDLE) && !q1_v && (fq_n == 0) &&
                  b_st[0] == B_FREE && b_st[1] == B_FREE && ms == M_IDLE && m_wout == 0 && !rp_act;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_IDLE; got_none <= 1'b0; q1_v <= 1'b0; fq_n <= '0; fq_hd <= '0;
            ms <= M_IDLE; m_wout <= '0; rp_act <= 1'b0; rp_pend <= '0;
            for (int b = 0; b < 2; b++) begin b_st[b] <= B_FREE; b_infl[b] <= '0; busy[b] <= '0; end
            perf_quads <= '0; perf_pixels <= '0;
        end else begin
            // ---------------- rasterizador ----------------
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
                        logic [15:0] tx, ty;
                        ty = 16'(32'(tile_id) / 32'(cfg.tiles_x));
                        tx = 16'(32'(tile_id) - 32'(ty) * 32'(cfg.tiles_x));
                        b_tx[rb] <= tx; b_ty[rb] <= ty;
                        b_infl[rb] <= '0; busy[rb] <= '0;
                        cclr[rb] <= {TP{cfg.flags[RT_CLEAR_COLOR]}};
                        dclr[rb] <= {TP{cfg.flags[RT_CLEAR_DEPTH]}};
                        r_cnt <= tile_cnt; r_k <= '0;
                        r_chunk_addr <= cfg.bin_base + (32'(tile_id) << 6);
                        if (!cfg.flags[RT_CLEAR_COLOR] || (!cfg.flags[RT_CLEAR_DEPTH] && cfg.depth_base != 0)) begin
                            b_st[rb] <= B_LOAD; rs <= R_WLOAD;
                        end else begin
                            b_st[rb] <= B_RAST; rs <= R_NEXT;
                        end
                    end
                end
                R_WLOAD: if (b_st[rb] == B_RAST) rs <= R_NEXT;
                R_NEXT: begin
                    if (r_k == r_cnt) rs <= R_END;
                    else if (r_k != 0 && (r_k % 15) == 0) begin
                        r_chunk_addr <= r_chunk[15*32 +: 32];
                        rs <= R_CHUNK;
                    end else if (r_k == 0) rs <= R_CHUNK;
                    else begin
                        r_tri_addr <= cfg.tri_base + (r_chunk[(r_k % 15)*32 +: 32] << 6);
                        rs <= R_TRI;
                    end
                end
                R_CHUNK: if (r_rd_go) rs <= R_CHUNKW;
                R_CHUNKW: if (r_rsp) begin
                    r_chunk <= mrsp.rdata;
                    r_tri_addr <= cfg.tri_base + (mrsp.rdata[(r_k % 15)*32 +: 32] << 6);
                    rs <= R_TRI;
                end
                R_TRI: if (r_rd_go) rs <= R_TRIW;
                R_TRIW: if (r_rsp) begin r_tri <= mrsp.rdata; rs <= R_SETUP; end
                R_SETUP: begin
                    if (s_skip) begin
                        r_k <= r_k + 1; rs <= R_NEXT;
                    end else begin
                        for (int e = 0; e < 3; e++) begin
                            logic signed [63:0] an, bn;
                            an = s_neg ? -s_A[e] : s_A[e];
                            bn = s_neg ? -s_B[e] : s_B[e];
                            eA[e] <= an <<< 8; eB[e] <= bn <<< 8;
                            eRow[e] <= s_neg ? -s_E[e] : s_E[e];
                            eCur[e] <= s_neg ? -s_E[e] : s_E[e];
                            eBias[e] <= !((an > 0) || (an == 0 && bn > 0));
                            rA[e] <= s_A[e] <<< 8; rB[e] <= s_B[e] <<< 8;
                            rRow[e] <= s_E[e]; rCur[e] <= s_E[e];
                        end
                        qx0 <= s_px0; qx1 <= s_px1; qy1 <= s_py1;
                        qx <= s_px0; qy <= s_py0;
                        t_inv <= r_tri[9*32 +: 32];
                        t_z0  <= r_tri[6*32 +: 32];
                        t_dz1 <= fp_add(r_tri[7*32 +: 32], {~r_tri[6*32+31], r_tri[6*32 +: 31]}, RM_RNE);
                        t_dz2 <= fp_add(r_tri[8*32 +: 32], {~r_tri[6*32+31], r_tri[6*32 +: 31]}, RM_RNE);
                        t_state <= r_tri[10*32 +: 16];
                        rs <= R_SCAN;
                    end
                end
                R_SCAN: if (q1_free) begin
                    // avança para o próximo quad
                    if (qx + 2 > qx1) begin
                        if (qy + 2 > qy1) begin
                            r_k <= r_k + 1; rs <= R_NEXT;
                        end
                        qx <= qx0; qy <= qy + 2;
                        for (int e = 0; e < 3; e++) begin
                            eRow[e] <= eRow[e] + (eB[e] <<< 1); eCur[e] <= eRow[e] + (eB[e] <<< 1);
                            rRow[e] <= rRow[e] + (rB[e] <<< 1); rCur[e] <= rRow[e] + (rB[e] <<< 1);
                        end
                    end else begin
                        qx <= qx + 2;
                        for (int e = 0; e < 3; e++) begin
                            eCur[e] <= eCur[e] + (eA[e] <<< 1);
                            rCur[e] <= rCur[e] + (rA[e] <<< 1);
                        end
                    end
                end
                R_END: begin
                    b_st[rb] <= B_DRAIN;
                    rs <= R_IDLE;
                end
                default: rs <= R_IDLE;
            endcase

            // ---------------- Q1 ----------------
            if (q1_free) begin
                q1_v <= (rs == R_SCAN) && (sc_cov != 0);
                q1_b <= rb; q1_x <= qx; q1_y <= qy; q1_cov <= sc_cov;
                for (int p = 0; p < 4; p++) begin q1_r1[p] <= sc_r1[p]; q1_r2[p] <= sc_r2[p]; end
                q1_tri <= r_tri_addr; q1_inv <= t_inv; q1_z0 <= t_z0; q1_dz1 <= t_dz1; q1_dz2 <= t_dz2;
                q1_st <= t_state;
            end

            // ---------------- Q2: Z, interlock, fila ----------------
            begin
                logic [QW:0] push;
                push = '0;
                if (q2_go && q2_cov != 0) begin
                    logic [QW-1:0] e;
                    e = fq_hd + QW'(fq_n);         // cauda atual (pops do ciclo só movem a cabeça)
                    fq_x[e] <= q1_x; fq_y[e] <= q1_y; fq_cov[e] <= q2_cov; fq_tri[e] <= q1_tri;
                    for (int p = 0; p < 4; p++) begin
                        fq_l1[e][p] <= q2_l1[p]; fq_l2[e][p] <= q2_l2[p]; fq_z[e][p] <= q2_z[p];
                    end
                    push = 1;
                    perf_quads <= perf_quads + 1;
                end
                fq_n  <= fq_n + push - fq_pop;
                fq_hd <= fq_hd + QW'(fq_pop);
            end

            // ---------------- ROP ----------------
            if (!rp_act && rop_valid) begin
                rp_act <= 1'b1; rp_pend <= rop_mask; rp_pos <= rop_pos; rp_col <= rop_color;
                rp_dep <= rop_depth; rp_hasd <= rop_has_depth;
            end else if (rp_act) begin
                if (rp_pend == 0) rp_act <= 1'b0;
                else begin
                    rp_pend[rp_l] <= 1'b0;
                end
            end

            // ---------------- atualizações dos tile buffers ----------------
            begin
                logic [15:0] dinc [2], ddec [2];
                dinc[0] = '0; dinc[1] = '0; ddec[0] = '0; ddec[1] = '0;
                // rasterizador: early-Z, estado e interlock
                if (q2_go && q2_cov != 0) begin
                    for (int p = 0; p < 4; p++) begin
                        if (q2_cov[p]) begin
                            busy[q1_b][q2_idx[p]] <= 1'b1;
                            pst[q1_b][q2_idx[p]]  <= q1_st;
                            if (q1_st[3] && !q1_st[14] && q1_st[4]) begin
                                dep[q1_b][q2_idx[p]]  <= q2_z[p];
                                dclr[q1_b][q2_idx[p]] <= 1'b0;
                            end
                            dinc[q1_b] = dinc[q1_b] + 1;
                        end
                    end
                end
                // ROP
                if (rp_act && rp_pend != 0 && rpv[30] && rp_bv) begin
                    logic [15:0] st;
                    logic        pass;
                    logic [31:0] d;
                    st = pst[rp_b][rp_idx];
                    d  = rd_depth(int'(rp_b), int'(rp_idx));
                    pass = 1'b1;
                    if (st[14] && st[3]) pass = zcmp(st[2:0], rp_hasd ? rp_dep[rp_l] : 32'h0, d);
                    if (rpv[28]) begin
                        busy[rp_b][rp_idx] <= 1'b0;
                        ddec[rp_b] = ddec[rp_b] + 1;
                        if (rpv[29] && pass) begin
                            if (!st[15]) begin
                                colr[rp_b][rp_idx] <= blend(st, rp_col[rp_l], rd_color(int'(rp_b), int'(rp_idx)));
                                cclr[rp_b][rp_idx] <= 1'b0;
                            end
                            if (st[14] && st[3] && st[4]) begin
                                dep[rp_b][rp_idx]  <= rp_hasd ? rp_dep[rp_l] : 32'h0;
                                dclr[rp_b][rp_idx] <= 1'b0;
                            end
                            perf_pixels <= perf_pixels + 1;
                        end
                    end
                end
                for (int b = 0; b < 2; b++) b_infl[b] <= b_infl[b] + dinc[b] - ddec[b];
            end

            // ---------------- movimentador ----------------
            m_wout <= m_wout + ((m_go && m_wr) ? 16'd1 : 16'd0) - (w_ack ? 16'd1 : 16'd0);
            case (ms)
                M_IDLE: begin
                    if (b_st[0] == B_LOAD || b_st[1] == B_LOAD) begin
                        mb <= (b_st[0] == B_LOAD) ? 1'b0 : 1'b1;
                        m_depth <= cfg.flags[RT_CLEAR_COLOR];   // pula a cor se ela for limpa
                        m_row <= '0; m_seg <= '0; ms <= M_LOAD;
                    end else if ((b_st[0] == B_DRAIN && b_infl[0] == 0 && !(q1_v && !q1_b)) ||
                                 (b_st[1] == B_DRAIN && b_infl[1] == 0 && !(q1_v && q1_b))) begin
                        logic bb;
                        bb = (b_st[0] == B_DRAIN && b_infl[0] == 0 && !(q1_v && !q1_b)) ? 1'b0 : 1'b1;
                        mb <= bb;
                        b_st[bb] <= B_RESOLVE;
                        m_depth <= cfg.flags[RT_NO_COLOR];
                        m_row <= '0; m_seg <= '0;
                        ms <= (cfg.flags[RT_NO_COLOR] && !cfg.flags[RT_STORE_DEPTH]) ? M_IDLE : M_RES;
                        if (cfg.flags[RT_NO_COLOR] && !cfg.flags[RT_STORE_DEPTH]) b_st[bb] <= B_FREE;
                    end
                end
                M_LOAD: if (m_go) ms <= M_LOADW;
                M_LOADW: if (m_rsp) begin
                    for (int i = 0; i < 16; i++) begin
                        int pi;
                        pi = int'(m_row) * TILE + int'(m_seg) * 16 + i;
                        if (m_depth) begin dep[mb][pi] <= mrsp.rdata[i*32 +: 32]; dclr[mb][pi] <= 1'b0; end
                        else begin colr[mb][pi] <= mrsp.rdata[i*32 +: 32]; cclr[mb][pi] <= 1'b0; end
                    end
                    ms <= M_LOAD;
                    if (m_last_seg) begin
                        m_seg <= '0;
                        if (m_last_row) begin
                            m_row <= '0;
                            if (!m_depth && !cfg.flags[RT_CLEAR_DEPTH] && cfg.depth_base != 0) m_depth <= 1'b1;
                            else begin b_st[mb] <= B_RAST; ms <= M_IDLE; end
                        end else m_row <= m_row + 1;
                    end else m_seg <= m_seg + 1;
                end
                M_RES: if (m_go) begin
                    if (m_last_seg) begin
                        m_seg <= '0;
                        if (m_last_row) begin
                            m_row <= '0;
                            if (!m_depth && cfg.flags[RT_STORE_DEPTH]) m_depth <= 1'b1;
                            else begin b_st[mb] <= B_FREE; ms <= M_IDLE; end
                        end else m_row <= m_row + 1;
                    end else m_seg <= m_seg + 1;
                end
                default: ms <= M_IDLE;
            endcase
        end
    end

endmodule
