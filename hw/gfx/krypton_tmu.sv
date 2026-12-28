`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_tmu
 * @brief Unidade de textura de um SM, em pipeline e tolerante a latência.
 *
 *  - KR.TEX/KR.TEXL: por lane (u, v, ponteiro do descritor) -> texel RGBA8 filtrado.
 *  - 2 lanes por ciclo com filtro bilinear (8 texels); trilinear usa 2 passos.
 *  - Coordenadas em ponto fixo 24.8 (floor exato de u*largura*256). LOD automático:
 *    maior derivada entre as lanes do quad 2x2 (lane 4q = (x,y), 4q+1 = (x+1,y),
 *    4q+2 = (x,y+1)), lod = log2 com mantissa linear, em 8.8.
 *  - Mipmap: nível 0, mais próximo ou trilinear; wrap: repete, clamp, espelha.
 *  - Formatos: RGBA8 linear, RGBA8 em blocos 4x4 (1 bloco = 1 linha de cache), RGB565,
 *    L8, A8, BC1 e BC3. A cache guarda os dados comprimidos; a descompressão é por
 *    texel, depois da leitura.
 *  - Cache com 4 bancos e prefetching (Igehy et al.): as tags são consultadas cedo, as
 *    faltas vão ao L2 e os acessos esperam em uma fila; os dados só são gravados na SRAM
 *    quando o acesso que faltou chega ao fim da fila. Várias faltas em voo por banco.
 *  - Até 4 instruções em voo, respondidas em ordem.
 */
module krypton_tmu
    import krypton_pkg::*;
#(
    parameter int NT      = 8,
    parameter int NW      = 8,
    parameter int SIZE_KB = 8,
    parameter int WAYS    = 4
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   inval,

    input  wire                   req_valid,
    output logic                  req_ready,
    input  wire  [$clog2(NW)-1:0] req_w,
    input  wire  [5:0]            req_rd,
    input  wire  [NT-1:0]         req_mask,
    input  wire  [4:0]            req_op,
    input  wire  [NT-1:0][31:0]   req_u,
    input  wire  [NT-1:0][31:0]   req_v,
    input  wire  [NT-1:0][31:0]   req_desc,

    output logic                  rsp_valid,
    input  wire                   rsp_ready,
    output logic [$clog2(NW)-1:0] rsp_w,
    output logic [5:0]            rsp_rd,
    output logic [NT-1:0]         rsp_mask,
    output logic [NT-1:0][31:0]   rsp_data,

    output logic                  mreq_valid,
    input  wire                   mreq_ready,
    output mreq_t                 mreq,
    input  wire                   mrsp_valid,
    input  mrsp_t                 mrsp,

    output logic [31:0]           perf_samples,
    output logic                  idle
);
    localparam int NQ   = NT / 4;
    localparam int QIW  = (NQ > 1) ? $clog2(NQ) : 1;
    localparam int BK   = 4;                                   // bancos da cache
    localparam int SETS = SIZE_KB * 1024 / 64 / BK / WAYS;
    localparam int IW   = $clog2(SETS);
    localparam int WW   = $clog2(WAYS);
    localparam int RB   = 8;                                   // faltas em voo por banco
    localparam int FD   = 16;                                  // fila de latência
    localparam int NB   = 4;                                   // instruções em voo
    localparam int DC   = 4;                                   // descritores guardados

    localparam logic [3:0] TF_RGBA8 = 4'd0, TF_RGBA8T = 4'd1, TF_565 = 4'd2, TF_L8 = 4'd3, TF_A8 = 4'd4,
                           TF_BC1 = 4'd5, TF_BC3 = 4'd6;

    // =====================================================================
    // Buffers de resposta (em ordem)
    // =====================================================================
    logic [NB-1:0]         rb_v, rb_done;
    logic [$clog2(NW)-1:0] rb_w    [NB];
    logic [5:0]            rb_rd   [NB];
    logic [NT-1:0]         rb_mask [NB];
    logic [NT-1:0][31:0]   rb_data [NB];
    logic [1:0]            rb_hd, rb_tl;
    assign rsp_valid = rb_v[rb_hd] && rb_done[rb_hd];
    assign rsp_w = rb_w[rb_hd]; assign rsp_rd = rb_rd[rb_hd]; assign rsp_mask = rb_mask[rb_hd];
    assign rsp_data = rb_data[rb_hd];
    assign idle = (rb_v == 0);

    // =====================================================================
    // A: instrução corrente, descritor e conversão para ponto fixo (2 lanes por ciclo)
    // =====================================================================
    logic                a_v, a_auto, a_half;
    logic [NT-1:0]       a_mask, a_pend;
    logic [NT-1:0][31:0] a_u, a_vv, a_desc;
    logic [1:0]          a_buf;
    logic [1:0][31:0]    a_su, a_sv;                            // lanes 0 e 1 do quad

    logic [DC-1:0]       d_v;
    logic [25:0]         d_tag  [DC];
    logic [31:0]         d_base [DC], d_cfg [DC];
    logic [12:0][31:0]   d_off  [DC];
    logic [1:0]          d_rr, d_vic;
    logic                d_req, d_wait;                         // falta de descritor
    logic [25:0]         d_ma;

    logic [QIW-1:0]      a_q;
    logic [3:0]          a_grp;
    logic [31:0]         a_cd;
    logic                a_dhit;
    logic [1:0]          a_di;
    always_comb begin
        a_q = '0;
        for (int q = NQ - 1; q >= 0; q--) if (a_pend[q*4 +: 4] != 0) a_q = QIW'(q);
        a_cd = '0;
        for (int l = 3; l >= 0; l--) if (a_pend[int'(a_q)*4 + l]) a_cd = a_desc[int'(a_q)*4 + l];
        for (int l = 0; l < 4; l++)
            a_grp[l] = a_pend[int'(a_q)*4 + l] && a_desc[int'(a_q)*4 + l][31:6] == a_cd[31:6];
        a_dhit = 1'b0; a_di = '0;
        for (int i = 0; i < DC; i++) if (d_v[i] && d_tag[i] == a_cd[31:6]) begin a_dhit = 1'b1; a_di = 2'(i); end
    end

    // floor(f * 2^(lg+8)) saturado em 32 bits
    function automatic logic [31:0] fix(input logic [31:0] f, input logic [3:0] lg);
        logic [9:0]  sh;                                        // expoente sem viés + lg + 8
        logic [54:0] m;
        logic [31:0] r;
        logic        st;
        sh = 10'(f[30:23]) + 10'(lg) + 10'd8 - 10'd127;
        if (f[30:23] == 8'hFF && f[22:0] != 0) return 32'h7FFF_FFFF;
        if (f[30:23] == 0) return (f[31] && f[22:0] != 0) ? 32'hFFFF_FFFF : 32'h0;
        if ($signed(sh) < 0) return f[31] ? 32'hFFFF_FFFF : 32'h0;
        if ($signed(sh) >= 31) return f[31] ? 32'h8000_0000 : 32'h7FFF_FFFF;
        m  = {31'b0, 1'b1, f[22:0]} << sh[4:0];
        r  = m[54:23]; st = |m[22:0];
        return f[31] ? (~r + 32'(!st)) : r;
    endfunction
    logic [1:0][31:0] cv_u, cv_v;
    always_comb for (int i = 0; i < 2; i++) begin
        cv_u[i] = fix(a_u [int'(a_q)*4 + (a_half ? 2 : 0) + i], d_cfg[a_di][3:0]);
        cv_v[i] = fix(a_vv[int'(a_q)*4 + (a_half ? 2 : 0) + i], d_cfg[a_di][7:4]);
    end

    typedef struct packed {
        logic [3:0][31:0] su, sv;
        logic [3:0]       grp;
        logic             lod;                                  // calcula LOD (quad completo)
        logic [1:0]       di;
        logic [1:0]       bf;
        logic [QIW-1:0]   q;
        logic             last;                                 // último grupo da instrução
    } quad_t;

    logic  l_v, b_v, l_rdy, b_rdy;
    quad_t l_q, b_q;
    wire   a_go   = a_v && a_dhit && (!a_half || l_rdy);
    wire   a_done = a_go && a_half;
    logic [NT-1:0] a_pend_nx;
    always_comb begin
        a_pend_nx = a_pend;
        a_pend_nx[{a_q, 2'b0} +: 4] = a_pend[{a_q, 2'b0} +: 4] & ~a_grp;
    end
    wire   a_fin  = a_done && (a_pend_nx == 0);
    assign req_ready = (!a_v || a_fin) && !rb_v[rb_tl];
    wire   req_go = req_valid && req_ready;

    // vítima da cache de descritores: não pode estar em uso adiante no pipeline
    always_comb begin
        d_vic = d_rr;
        for (int k = 0; k < 3; k++)
            if ((l_v && l_q.di == d_vic) || (b_v && b_q.di == d_vic)) d_vic = d_vic + 2'd1;
    end

    // =====================================================================
    // L: maior derivada do quad
    // =====================================================================
    function automatic logic [31:0] adiff(input logic [31:0] a, input logic [31:0] b);
        logic signed [32:0] d;
        d = $signed({a[31], a}) - $signed({b[31], b});
        return d[32] ? 32'(-d) : d[31:0];
    endfunction
    logic [31:0] l_rho, l_d [4];
    always_comb begin
        l_d[0] = adiff(l_q.su[1], l_q.su[0]); l_d[1] = adiff(l_q.sv[1], l_q.sv[0]);
        l_d[2] = adiff(l_q.su[2], l_q.su[0]); l_d[3] = adiff(l_q.sv[2], l_q.sv[0]);
        l_rho = l_d[0];
        for (int i = 1; i < 4; i++) if (l_d[i] > l_rho) l_rho = l_d[i];
    end

    // =====================================================================
    // B: nível e coordenadas de cada passo (par de lanes, nível)
    // =====================================================================
    logic [31:0] b_rho;
    logic        b_pair, b_ph;
    wire  [31:0] b_cfg  = d_cfg[b_q.di];
    wire  [3:0]  b_lw   = b_cfg[3:0], b_lh = b_cfg[7:4], b_lmax = b_cfg[11:8];
    wire  [1:0]  b_mip  = b_cfg[18:17];
    logic [12:0] b_lod;                                         // 5.8, já recortado
    always_comb begin
        logic [4:0]  e;
        logic [31:0] n;
        logic [12:0] v;
        e = '0;
        for (int i = 8; i < 32; i++) if (b_rho[i]) e = 5'(i - 8);
        n = b_rho >> e;
        v = {e, n[7:0]};
        if (!b_q.lod || b_mip == 0 || b_rho[31:8] == 0) b_lod = '0;
        else b_lod = (v > {1'b0, b_lmax, 8'b0}) ? {1'b0, b_lmax, 8'b0} : v;
    end
    wire        b_tri = (b_mip == 2'd2) && (b_lod[7:0] != 0) && (b_lod[12:8] < 5'(b_lmax));
    logic [3:0] b_lev;
    always_comb begin
        logic [12:0] r;
        r = b_lod + 13'd128;
        case (b_mip)
            2'd1:    b_lev = (r[12:8] > 5'(b_lmax)) ? b_lmax : r[11:8];
            2'd2:    b_lev = b_lod[11:8] + 4'(b_ph);
            default: b_lev = '0;
        endcase
    end

    function automatic logic [14:0] wrapc(input logic signed [25:0] i, input logic [3:0] lg, input logic [1:0] m);
        logic [15:0] sz;
        logic [14:0] mk;
        sz = 16'd1 << lg; mk = 15'(sz - 16'd1);
        case (m)
            2'd1:    return i[25] ? 15'd0 : (i[24:0] >= 25'(sz)) ? mk : i[14:0];
            2'd2:    return (|(i[15:0] & sz)) ? (~i[14:0] & mk) : (i[14:0] & mk);
            default: return i[14:0] & mk;
        endcase
    endfunction

    typedef struct packed {
        logic             tri_a, tri_b;                         // primeiro / segundo nível do trilinear
        logic [7:0]       fr;
        logic [1:0][7:0]  fx, fy;
        logic [1:0]       m;                                    // lanes válidas
        logic [1:0]       bf;
        logic [QIW:0]     pr;                                   // índice do par
        logic             last;
        logic [3:0]       fmt;
    } side_t;
    logic             c_v, c_rdy;
    side_t            c_s, b_s;
    logic [31:0]      c_base;
    logic [3:0]       c_lwl;
    logic [1:0][1:0][14:0] c_x, c_y, b_x, b_y;                  // [lane][0/1]
    logic [3:0]       b_lwl, b_lhl;
    always_comb begin
        b_lwl = (b_lw > b_lev) ? b_lw - b_lev : 4'd0;
        b_lhl = (b_lh > b_lev) ? b_lh - b_lev : 4'd0;
        b_s = '0;
        for (int i = 0; i < 2; i++) begin
            logic signed [32:0] s, t;
            s = $signed(b_q.su[{b_pair, i[0]}]) >>> ((b_lw > b_lev) ? b_lev : b_lw);
            t = $signed(b_q.sv[{b_pair, i[0]}]) >>> ((b_lh > b_lev) ? b_lev : b_lh);
            if (b_cfg[16]) begin
                s = s - 33'sd128; t = t - 33'sd128;
                b_s.fx[i] = s[7:0]; b_s.fy[i] = t[7:0];
            end
            b_x[i][0] = wrapc(26'(s >>> 8), b_lwl, b_cfg[13:12]);
            b_x[i][1] = wrapc(26'(s >>> 8) + 26'sd1, b_lwl, b_cfg[13:12]);
            b_y[i][0] = wrapc(26'(t >>> 8), b_lhl, b_cfg[15:14]);
            b_y[i][1] = wrapc(26'(t >>> 8) + 26'sd1, b_lhl, b_cfg[15:14]);
        end
        b_s.tri_a = b_tri && !b_ph; b_s.tri_b = b_tri && b_ph; b_s.fr = b_lod[7:0];
        b_s.m = b_q.grp[{b_pair, 1'b0} +: 2]; b_s.bf = b_q.bf; b_s.pr = {b_q.q, b_pair};
        b_s.fmt = b_cfg[22:19];
    end
    wire b_plast = b_pair || (b_q.grp[3:2] == 0);
    wire b_end   = b_plast && (!b_tri || b_ph);
    wire b_go    = b_v && c_rdy;
    assign b_rdy = !b_v || (b_go && b_end);
    assign l_rdy = !l_v || b_rdy;

    // =====================================================================
    // C: endereço dos 8 texels
    // =====================================================================
    typedef struct packed {
        logic [25:0] line;
        logic [5:0]  off;
        logic [3:0]  ti;                                        // texel dentro do bloco comprimido
        logic [1:0]  bk;
    } texa_t;
    texa_t [7:0] c_t, s_t;
    logic        s_v, s_rdy;
    side_t       s_s;
    logic [7:0]  s_pend;
    always_comb begin
        for (int i = 0; i < 8; i++) begin
            logic [14:0] x, y;
            logic [31:0] li, bi, by, ad;
            logic        blk;
            x = c_x[i >> 2][i & 1]; y = c_y[i >> 2][(i >> 1) & 1];
            li = (32'(y) << c_lwl) | 32'(x);
            bi = (32'(y[14:2]) << ((c_lwl > 2) ? c_lwl - 4'd2 : 4'd0)) | 32'(x[14:2]);
            blk = 1'b0;
            case (c_s.fmt)
                TF_RGBA8T: begin by = {bi[25:0], y[1:0], x[1:0], 2'b0}; blk = 1'b1; end
                TF_565:    by = {li[30:0], 1'b0};
                TF_L8, TF_A8: by = li;
                TF_BC1:    begin by = {bi[28:0], 3'b0}; blk = 1'b1; end
                TF_BC3:    begin by = {bi[27:0], 4'b0}; blk = 1'b1; end
                default:   by = {li[29:0], 2'b0};
            endcase
            ad = c_base + by;
            c_t[i].line = ad[31:6]; c_t[i].off = ad[5:0]; c_t[i].ti = {y[1:0], x[1:0]};
            c_t[i].bk = {blk ? y[2] : y[0], ad[6]};
        end
    end
    // texels necessários: só o primeiro de cada lane sem filtro (fx = fy = 0)
    logic [7:0] c_need;
    always_comb for (int i = 0; i < 8; i++)
        c_need[i] = c_s.m[i >> 2] && (!i[0] || c_s.fx[i >> 2] != 0) && (!i[1] || c_s.fy[i >> 2] != 0);
    assign c_rdy = !c_v || s_rdy;

    // =====================================================================
    // S: escolhe uma linha por banco; repete até servir todos os texels
    // =====================================================================
    typedef struct packed {
        side_t            s;
        logic             fin;                                  // último acesso do conjunto
        logic [7:0]       srv;
        logic [7:0]       clr;                                  // primeiro acesso: zera os texels
        logic [7:0][1:0]  bk;
        logic [7:0][5:0]  off;
        logic [7:0][3:0]  ti;
        logic [BK-1:0]    use_b, miss;
        logic [BK-1:0][IW+WW-1:0] loc;
    } beat_t;
    logic              t_v, t_rdy, s_first;
    beat_t             t_b, s_b;
    logic [BK-1:0][25:0] s_line, t_line;
    always_comb begin
        s_b = '0; s_line = '0;
        for (int b = 0; b < BK; b++)
            for (int i = 7; i >= 0; i--)
                if (s_pend[i] && s_t[i].bk == 2'(b)) begin s_line[b] = s_t[i].line; s_b.use_b[b] = 1'b1; end
        for (int i = 0; i < 8; i++) begin
            s_b.srv[i] = s_pend[i] && s_t[i].line == s_line[s_t[i].bk];
            s_b.bk[i] = s_t[i].bk; s_b.off[i] = s_t[i].off; s_b.ti[i] = s_t[i].ti;
        end
        s_b.s = s_s;
        s_b.fin = ((s_pend & ~s_b.srv) == 0);
        s_b.clr = {8{s_first}};
    end
    wire   s_go  = s_v && t_rdy;
    assign s_rdy = !s_v || (s_go && s_b.fin);

    // =====================================================================
    // T: tags e reserva no buffer de faltas
    // =====================================================================
    logic [WAYS-1:0][25-IW:0] tg [BK];                       // etiquetas do conjunto consultado
    logic [WAYS-1:0] tv   [BK][SETS];
    logic [WW-1:0]   trr  [BK][SETS];
    logic [2:0]      m_hd [BK], m_tl [BK], m_is [BK];           // cabeça, cauda e próximo a pedir
    logic [3:0]      m_n  [BK], m_ni [BK];                      // ocupação e pedidos por enviar
    logic [25:0]     m_ad [BK][RB];
    logic [RB-1:0]   m_ok [BK];                                 // dado já chegou
    logic [3:0]      fq_wp, fq_rp;
    logic [4:0]      fq_cnt;
    beat_t           fq [FD];

    function automatic logic [IW-1:0] cidx(input logic [25:0] a);
        return a[0 +: IW] ^ a[IW +: IW] ^ a[2*IW +: IW];
    endfunction
    beat_t           t_o;
    logic            t_full;
    logic [BK-1:0][IW-1:0] t_ix;
    always_comb begin
        t_o = t_b; t_full = (fq_cnt == 5'(FD));
        for (int b = 0; b < BK; b++) begin
            logic hit;
            logic [WW-1:0] wy;
            t_ix[b] = cidx({1'b0, t_line[b][25:1]});            // o bit 0 já escolhe o banco
            hit = 1'b0; wy = trr[b][t_ix[b]];
            for (int w = 0; w < WAYS; w++)
                if (tv[b][t_ix[b]][w] && tg[b][w] == t_line[b][25:IW]) begin hit = 1'b1; wy = WW'(w); end
            t_o.miss[b] = t_b.use_b[b] && !hit;
            t_o.loc[b]  = {t_ix[b], wy};
            if (t_o.miss[b] && m_n[b] == 4'(RB)) t_full = 1'b1;
        end
    end
    wire   t_go  = t_v && !t_full;
    for (genvar b = 0; b < BK; b++) begin : g_tag
        krypton_rf_1w #(.DEPTH(SETS), .W(WAYS * (26 - IW)), .WE_W(26 - IW)) u_tag (
            .clk(clk), .we((t_go && t_o.miss[b]) ? WAYS'(1) << t_o.loc[b][WW-1:0] : '0), .wa(t_ix[b]),
            .wd({WAYS{t_line[b][25:IW]}}), .ra(t_ix[b]), .rd(tg[b]));
    end
    assign t_rdy = !t_v || t_go;

    // ---------------- pedidos ao L2 ----------------
    logic [1:0] is_rr, is_b;
    logic       is_any;
    always_comb begin
        is_any = 1'b0; is_b = '0;
        for (int k = 3; k >= 0; k--) if (m_ni[2'(is_rr + 2'(k))] != 0) begin is_any = 1'b1; is_b = is_rr + 2'(k); end
        mreq = '0; mreq_valid = d_req || is_any;
        if (d_req) begin mreq.addr = {d_ma, 6'b0}; mreq.tag = 12'h041; end
        else begin
            mreq.addr = {m_ad[is_b][m_is[is_b]], 6'b0};
            mreq.tag  = {6'b0, m_is[is_b], is_b, 1'b1};
        end
    end
    wire is_go = is_any && !d_req && mreq_ready;
    wire r_tex = mrsp_valid && !mrsp.tag[6];
    wire r_dsc = mrsp_valid && mrsp.tag[6];

    // =====================================================================
    // H: fim da fila. H0 lê o buffer de faltas, H1 grava/lê a SRAM, H2 seleciona
    // =====================================================================
    beat_t         h0, h1, h2;
    logic          h_go, h1_v, h2_v;
    always_comb begin
        h0 = fq[fq_rp]; h_go = (fq_cnt != 0);
        for (int b = 0; b < BK; b++) if (h0.miss[b] && !m_ok[b][m_hd[b]]) h_go = 1'b0;
    end
    logic [511:0] bk_d [BK];
    for (genvar b = 0; b < BK; b++) begin : g_bank
        logic [511:0] m_d;
        krypton_ram_1r1w #(.DEPTH(RB), .W(512), .WE_W(512)) u_miss (
            .clk(clk), .re(h_go && h0.miss[b]), .ra(m_hd[b]), .rd(m_d),
            .we(r_tex && mrsp.tag[2:1] == 2'(b)), .wa(mrsp.tag[5:3]), .wd(mrsp.rdata));
        krypton_ram_1r1w #(.DEPTH(SETS * WAYS), .W(512), .WE_W(512)) u_data (
            .clk(clk), .re(h1_v && h1.use_b[b]), .ra(h1.loc[b]), .rd(bk_d[b]),
            .we(h1_v && h1.miss[b]), .wa(h1.loc[b]), .wd(m_d));
    end

    // H2: 128 bits por texel (bloco BC3); formatos sem blocos só usam os 32 de baixo
    logic              d1_v;
    beat_t             d1;
    logic [7:0][127:0] d1_w;
    logic [7:0][127:0] h2_w;
    always_comb for (int i = 0; i < 8; i++) begin
        logic [127:0] q;
        q = bk_d[h2.bk[i]][h2.off[i][5:4]*128 +: 128];
        h2_w[i] = (h2.s.fmt == TF_BC3) ? q : (h2.s.fmt == TF_BC1) ? {64'b0, q[h2.off[i][3]*64 +: 64]}
                                           : {96'b0, q[h2.off[i][3:2]*32 +: 32]};
    end

    // =====================================================================
    // D: conversão de formato
    // =====================================================================
    function automatic logic [23:0] x565(input logic [15:0] c);  // {b,g,r}
        return {c[4:0], c[4:2], c[10:5], c[10:9], c[15:11], c[15:13]};
    endfunction
    function automatic logic [7:0] third(input logic [7:0] a, input logic [7:0] b);   // (2a+b+1)/3
        logic [9:0] s;
        s = {1'b0, a, 1'b0} + 10'(b) + 10'd1;
        return 8'((21'(s) * 21'd683) >> 11);
    endfunction
    function automatic logic [31:0] bc1(input logic [63:0] b, input logic [3:0] t, input logic op);
        logic [23:0] c0, c1, o;
        logic [1:0]  i;
        c0 = x565(b[15:0]); c1 = x565(b[31:16]); i = b[32 + t*2 +: 2];
        o = '0;
        if (i == 2'd0) o = c0;
        else if (i == 2'd1) o = c1;
        else if (op || b[15:0] > b[31:16])
            for (int k = 0; k < 3; k++)
                o[k*8 +: 8] = i[0] ? third(c1[k*8 +: 8], c0[k*8 +: 8]) : third(c0[k*8 +: 8], c1[k*8 +: 8]);
        else if (i == 2'd2) for (int k = 0; k < 3; k++) o[k*8 +: 8] = 8'((9'(c0[k*8 +: 8]) + 9'(c1[k*8 +: 8])) >> 1);
        else return 32'h0;
        return {8'hFF, o};
    endfunction
    function automatic logic [7:0] bc3a(input logic [63:0] b, input logic [3:0] t);
        logic [2:0]  i;
        logic [10:0] s;
        logic [3:0]  n;
        i = b[16 + t*3 +: 3];
        if (i == 0) return b[7:0];
        if (i == 1) return b[15:8];
        if (b[7:0] <= b[15:8]) begin
            if (i == 6) return 8'd0;
            if (i == 7) return 8'd255;
            n = 4'd6 - 4'(i);
            s = 11'(b[7:0]) * 11'(n) + 11'(b[15:8]) * 11'(4'(i) - 4'd1) + 11'd2;
            return 8'((27'(s) * 27'd13108) >> 16);
        end
        n = 4'd8 - 4'(i);
        s = 11'(b[7:0]) * 11'(n) + 11'(b[15:8]) * 11'(4'(i) - 4'd1) + 11'd3;
        return 8'((27'(s) * 27'd9363) >> 16);
    endfunction
    logic [7:0][31:0] d_tx, acc, full;
    always_comb for (int i = 0; i < 8; i++) begin
        logic [15:0] h;
        logic [7:0]  y;
        logic [31:0] c;
        h = d1.off[i][1] ? d1_w[i][31:16] : d1_w[i][15:0];
        y = d1.off[i][0] ? h[15:8] : h[7:0];
        c = '0;
        case (d1.s.fmt)
            TF_565:  c = {8'hFF, x565(h)};
            TF_L8:   c = {8'hFF, y, y, y};
            TF_A8:   c = {y, 24'hFFFFFF};
            TF_BC1:  c = bc1(d1_w[i][63:0], d1.ti[i], 1'b0);
            TF_BC3:  begin c = bc1(d1_w[i][127:64], d1.ti[i], 1'b1); c[31:24] = bc3a(d1_w[i][63:0], d1.ti[i]); end
            default: c = d1_w[i][31:0];
        endcase
        d_tx[i] = c;
        full[i] = d1.srv[i] ? d_tx[i] : d1.clr[i] ? 32'h0 : acc[i];
    end

    // =====================================================================
    // F: filtros
    // =====================================================================
    function automatic logic [31:0] lerp4(input logic [31:0] a, input logic [31:0] b, input logic [7:0] f);
        logic [31:0] o;
        for (int c = 0; c < 4; c++)
            o[c*8 +: 8] = 8'((17'(a[c*8 +: 8]) * (17'd256 - 17'(f)) + 17'(b[c*8 +: 8]) * 17'(f) + 17'd128) >> 8);
        return o;
    endfunction
    logic             f0_v, f1_v, f2_v;
    side_t            f0_s, f1_s, f2_s;
    logic [7:0][31:0] f0_t;
    logic [1:0][1:0][31:0] f1_h;
    logic [1:0][31:0] f2_c, f_c0, f_out;
    always_comb for (int i = 0; i < 2; i++) f_out[i] = f2_s.tri_b ? lerp4(f_c0[i], f2_c[i], f2_s.fr) : f2_c[i];

    // =====================================================================
    // Registradores
    // =====================================================================
    always_ff @(posedge clk) begin
        if (req_go) begin
            a_mask <= req_mask; a_auto <= (req_op == TEX_AUTO); a_u <= req_u; a_vv <= req_v; a_desc <= req_desc;
            a_buf <= rb_tl;
            rb_w[rb_tl] <= req_w; rb_rd[rb_tl] <= req_rd; rb_mask[rb_tl] <= req_mask;
        end
        if (a_go && !a_half) begin a_su <= cv_u; a_sv <= cv_v; end
        if (a_done) begin
            l_q.su <= {cv_u, a_su}; l_q.sv <= {cv_v, a_sv}; l_q.grp <= a_grp;
            l_q.lod <= a_auto && (&a_mask[int'(a_q)*4 +: 4]);
            l_q.di <= a_di; l_q.bf <= a_buf; l_q.q <= a_q; l_q.last <= (a_pend_nx == 0);
        end
        if (l_v && b_rdy) begin b_q <= l_q; b_rho <= l_rho; end
        if (b_go) begin
            c_s <= b_s; c_s.last <= b_q.last && b_end; c_x <= b_x; c_y <= b_y; c_lwl <= b_lwl;
            c_base <= d_base[b_q.di] + d_off[b_q.di][b_lev];
        end
        if (c_v && s_rdy) begin s_t <= c_t; s_s <= c_s; end
        if (s_go) begin t_b <= s_b; t_line <= s_line; end
        if (t_go) begin
            fq[fq_wp] <= t_o;
            for (int b = 0; b < BK; b++) if (t_o.miss[b]) begin
                m_ad[b][m_tl[b]] <= t_line[b];
            end
        end
        if (r_dsc) begin
            d_tag[d_vic] <= d_ma; d_base[d_vic] <= mrsp.rdata[31:0]; d_cfg[d_vic] <= mrsp.rdata[63:32];
            d_off[d_vic] <= mrsp.rdata[64 +: 13*32];
        end
        if (h_go) h1 <= h0;
        if (h1_v) h2 <= h1;
        if (h2_v) begin
            d1 <= h2;
            for (int i = 0; i < 8; i++) if (h2.srv[i]) d1_w[i] <= h2_w[i];
        end
        if (d1_v) begin acc <= full; if (d1.fin) begin f0_t <= full; f0_s <= d1.s; end end
        if (f0_v) begin
            f1_s <= f0_s;
            for (int i = 0; i < 2; i++) for (int y = 0; y < 2; y++)
                f1_h[i][y] <= lerp4(f0_t[i*4 + y*2], f0_t[i*4 + y*2 + 1], f0_s.fx[i]);
        end
        if (f1_v) begin
            f2_s <= f1_s;
            for (int i = 0; i < 2; i++) f2_c[i] <= lerp4(f1_h[i][0], f1_h[i][1], f1_s.fy[i]);
        end
        if (f2_v) begin
            if (f2_s.tri_a) f_c0 <= f2_c;
            else for (int i = 0; i < 2; i++) if (f2_s.m[i]) rb_data[f2_s.bf][{f2_s.pr, 1'(i)}] <= f_out[i];
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            a_v <= 1'b0; a_half <= 1'b0; a_pend <= '0; l_v <= 1'b0; b_v <= 1'b0; b_pair <= 1'b0; b_ph <= 1'b0;
            c_v <= 1'b0; s_v <= 1'b0; s_pend <= '0; s_first <= 1'b1; t_v <= 1'b0;
            h1_v <= 1'b0; h2_v <= 1'b0; d1_v <= 1'b0; f0_v <= 1'b0; f1_v <= 1'b0; f2_v <= 1'b0;
            rb_v <= '0; rb_done <= '0; rb_hd <= '0; rb_tl <= '0;
            d_v <= '0; d_rr <= '0; d_req <= 1'b0; d_wait <= 1'b0; d_ma <= '0;
            fq_wp <= '0; fq_rp <= '0; fq_cnt <= '0; is_rr <= '0; perf_samples <= '0;
            for (int b = 0; b < BK; b++) begin
                m_hd[b] <= '0; m_tl[b] <= '0; m_is[b] <= '0; m_n[b] <= '0; m_ni[b] <= '0; m_ok[b] <= '0;
                for (int s = 0; s < SETS; s++) begin tv[b][s] <= '0; trr[b][s] <= '0; end
            end
        end else begin
            // A
            if (req_go) begin
                a_v <= (req_mask != 0); a_pend <= req_mask; a_half <= 1'b0;
                rb_v[rb_tl] <= 1'b1; rb_done[rb_tl] <= (req_mask == 0); rb_tl <= rb_tl + 2'd1;
            end else begin
                if (a_go) a_half <= !a_half;
                if (a_done) begin a_pend <= a_pend_nx; if (a_fin) a_v <= 1'b0; end
            end
            if (rsp_valid && rsp_ready) begin rb_v[rb_hd] <= 1'b0; rb_hd <= rb_hd + 2'd1; end
            // descritores
            if (a_v && !a_dhit && !d_wait) begin d_req <= 1'b1; d_wait <= 1'b1; d_ma <= a_cd[31:6]; end
            if (d_req && mreq_ready) d_req <= 1'b0;
            if (r_dsc) begin d_wait <= 1'b0; d_v[d_vic] <= 1'b1; d_rr <= d_vic + 2'd1; end
            // L, B
            if (l_rdy) l_v <= a_done;
            if (b_rdy) begin
                b_v <= l_v; b_ph <= 1'b0; b_pair <= (l_q.grp[1:0] == 0);
            end else if (b_go) begin
                if (b_tri && !b_ph) b_ph <= 1'b1;
                else begin b_ph <= 1'b0; b_pair <= 1'b1; end
            end
            // C, S, T
            if (c_rdy) c_v <= b_v;
            if (s_rdy) begin s_v <= c_v; s_pend <= c_v ? c_need : '0; s_first <= 1'b1; end
            else if (s_go) begin s_pend <= s_pend & ~s_b.srv; s_first <= 1'b0; end
            if (t_rdy) t_v <= s_v;
            if (t_go) fq_wp <= fq_wp + 4'd1;
            if (h_go) fq_rp <= fq_rp + 4'd1;
            fq_cnt <= fq_cnt + 5'(t_go) - 5'(h_go);
            if (is_go) is_rr <= is_b + 2'd1;
            for (int b = 0; b < BK; b++) begin
                logic al, fr, is;
                al = t_go && t_o.miss[b]; fr = h_go && h0.miss[b]; is = is_go && is_b == 2'(b);
                if (al) begin
                    m_tl[b] <= m_tl[b] + 3'd1; m_ok[b][m_tl[b]] <= 1'b0;
                    tv[b][t_ix[b]][t_o.loc[b][WW-1:0]] <= 1'b1;
                    trr[b][t_ix[b]] <= t_o.loc[b][WW-1:0] + 1'b1;
                end
                if (fr) m_hd[b] <= m_hd[b] + 3'd1;
                if (is) m_is[b] <= m_is[b] + 3'd1;
                m_n[b]  <= m_n[b]  + 4'(al) - 4'(fr);
                m_ni[b] <= m_ni[b] + 4'(al) - 4'(is);
                if (r_tex && mrsp.tag[2:1] == 2'(b)) m_ok[b][mrsp.tag[5:3]] <= 1'b1;
            end
            // H..F: sem contrapressão (o destino já está reservado)
            h1_v <= h_go; h2_v <= h1_v; d1_v <= h2_v;
            f0_v <= d1_v && d1.fin; f1_v <= f0_v; f2_v <= f1_v;
            if (f2_v) begin
                if (!f2_s.tri_a) perf_samples <= perf_samples + 32'(f2_s.m[0]) + 32'(f2_s.m[1]);
                if (f2_s.last) rb_done[f2_s.bf] <= 1'b1;
            end
            if (inval) begin
                d_v <= '0;
                for (int b = 0; b < BK; b++) for (int s = 0; s < SETS; s++) tv[b][s] <= '0;
            end
        end
    end

`ifndef SYNTHESIS
    logic [31:0] pf_beat, pf_miss, pf_hwait, pf_full, pf_set;
    always_ff @(posedge clk) begin
        if (!rst_n) begin pf_beat <= 0; pf_miss <= 0; pf_hwait <= 0; pf_full <= 0; pf_set <= 0; end
        else begin
            if (t_go) begin pf_beat <= pf_beat + 1; pf_miss <= pf_miss + 32'($countones(t_o.miss)); end
            if (t_go && t_b.fin) pf_set <= pf_set + 1;
            if (fq_cnt != 0 && !h_go) pf_hwait <= pf_hwait + 1;
            if (t_v && t_full) pf_full <= pf_full + 1;
        end
    end
    final if ($test$plusargs("krperf"))
        $display("perf tmu: passos=%0d acessos=%0d faltas=%0d espera_dado=%0d fila_cheia=%0d amostras=%0d",
                 pf_set, pf_beat, pf_miss, pf_hwait, pf_full, perf_samples);
`endif
endmodule
