`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_lsu
 * @brief Unidade de load/store do núcleo Krypton com a D$ (write-through, não bloqueante).
 *
 *  - Um contexto por warp: instruções de warps diferentes avançam sobrepostas; as de um
 *    mesmo warp, em ordem (uma por vez).
 *  - Coalescência: as lanes ativas são agrupadas por linha de 64 B; cada grupo vira um
 *    único acesso. Até 1 grupo por ciclo.
 *      ENTRADA  endereços por lane -> contexto do warp
 *      Q        contexto em execução: vem direto da entrada, ou do banco se havia fila
 *      G        separa o próximo grupo de lanes (um contexto por vez, 1 grupo por ciclo)
 *      W        stores e AMOs: combina os dados do grupo numa linha (loads pulam)
 *      T        tags; acerto lê só a via certa da SRAM; falta, store e AMO vão ao L2
 *      D        alinhamento e escrita no resultado do contexto
 *  - Até NM faltas/AMOs em voo. Um store ou AMO para uma linha em voo faz com que ela não
 *    seja instalada na cache (o dado pedido pode ser anterior à escrita).
 *  - Acessos têm de ser alinhados ao seu tamanho (os bits baixos do endereço são ignorados).
 *  - Janela LOCAL (pilha): o endereço por thread é remapeado de forma que a mesma
 *    palavra da pilha de todas as lanes de um warp fique contígua
 *    (fis = base + warp_hw*NT*2^stk + (off/4)*NT*4 + lane*4 + off%4).
 *  - Janela SMEM: memória compartilhada on-chip (1 linha por ciclo).
 *  - Stores: atualizam a linha presente; alocam se cobrirem a linha inteira.
 *  - AMO: um acesso por lane, executado no L2.
 *  - FENCE: espera todos os acessos e as confirmações das escritas e invalida a D$.
 */
module krypton_lsu
    import krypton_pkg::*;
#(
    parameter int NT      = 8,
    parameter int NW      = 8,
    parameter int SMEM_KB = 16,
    parameter int SIZE_KB = 16,
    parameter int WAYS    = 4,
    parameter int NM      = 8,
    parameter int CORE_ID = 0
)(
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire  [31:0]          cfg_local_base,
    input  wire  [4:0]           cfg_stack_log2,

    input  wire                  in_valid,
    output logic                 in_ready,      // depende de in_w
    input  wire  [$clog2(NW)-1:0] in_w,
    input  wire  [NT-1:0]        in_mask,
    input  wire  [4:0]           in_op,
    input  amo_op_t              in_amo,
    input  wire  [5:0]           in_rd,
    input  wire                  in_wb,
    input  wire  [NT-1:0][31:0]  in_base,
    input  wire  [31:0]          in_imm,
    input  wire  [NT-1:0][31:0]  in_wdata,

    output logic                 out_valid,
    input  wire                  out_ready,
    output logic [$clog2(NW)-1:0] out_w,
    output logic [NT-1:0]        out_mask,
    output logic [5:0]           out_rd,
    output logic                 out_wb,
    output logic [NT-1:0][31:0]  out_data,

    input  wire                  inval_req,     // com a LSU ociosa
    output logic                 inval_done,

    output logic                 mreq_valid,
    input  wire                  mreq_ready,
    output mreq_t                mreq,
    input  wire                  mrsp_valid,
    input  mrsp_t                mrsp,

    output logic                 busy,
    output logic [NW-1:0]        warp_busy,     // warp com acesso em andamento
    output logic [31:0]          perf_hits,
    output logic [31:0]          perf_misses
);
    localparam int WID_W    = $clog2(NW);
    localparam int LNT      = $clog2(NT);
    localparam int SM_LINES = SMEM_KB * 1024 / 64;
    localparam int SM_IDX   = $clog2(SM_LINES);
    localparam int SETS     = SIZE_KB * 1024 / 64 / WAYS;
    localparam int IW       = $clog2(SETS);
    localparam int WW       = $clog2(WAYS);
    localparam int MW       = $clog2(NM);

    // =====================================================================
    // Contextos (um por warp)
    // =====================================================================
    logic [NW-1:0]        c_v, c_fence;
    logic [NW-1:0]        c_wait;                          // no banco, à espera de Q
    logic [NT-1:0]        c_mask [NW], c_sm [NW];
    logic [4:0]           c_op   [NW];
    amo_op_t              c_amo  [NW];
    logic [5:0]           c_rd   [NW];
    logic                 c_wb   [NW];
    logic [LNT+1:0]       c_cnt  [NW];                     // grupos em andamento
    logic [NT-1:0][31:0]  g_ca, g_cd;                      // endereço e dado do contexto em G
    logic [NT-1:0][5:0]   x_off;                           // deslocamento na linha, contexto em D

    logic                 any_fence;
    assign any_fence = |(c_v & c_fence);
    wire   out_fire  = out_valid && out_ready;
    assign in_ready  = (!c_v[in_w] || (out_fire && out_w == in_w)) && !any_fence;
    wire   in_fire   = in_valid && in_ready;

    // endereço efetivo
    logic [NT-1:0][31:0] eff;
    logic [NT-1:0]       esm;
    always_comb begin
        for (int l = 0; l < NT; l++) begin
            logic [31:0] va, off, hw;
            va = in_base[l] + in_imm;
            off = va - LOCAL_BASE;
            hw  = CORE_ID * NW + 32'(in_w);
            esm[l] = (va[31:24] == SMEM_BASE[31:24]);
            eff[l] = va;
            if (va[31:24] == LOCAL_BASE[31:24])
                eff[l] = cfg_local_base + ((hw << (cfg_stack_log2 + LNT)))
                       + ((off >> 2) << (LNT + 2)) + (32'(l) << 2) + {30'b0, off[1:0]};
        end
    end

    // =====================================================================
    // Q: contexto em execução
    // =====================================================================
    logic                 q_v, q_st, q_am, w_v;
    logic [WID_W-1:0]     q_c, g_c;
    logic [NT-1:0]        q_pend, q_sm;
    logic [NT-1:0][31:0]  q_a, q_d;                        // dado já repetido nas posições possíveis da palavra
    logic [NT-1:0][3:0]   q_be;
    amo_op_t              q_amo;
    logic                 t_rdy, g_go, q_last;
    wire                  q_free = !q_v || (g_go && q_last);
    wire                  q_mem  = q_free && (c_wait != 0);
    wire                  in_acc = in_fire && (in_op != LSU_FENCE) && (in_mask != 0);
    wire                  q_byp  = q_free && (c_wait == 0) && in_acc;
    always_comb begin
        g_c = q_c;
        for (int i = NW; i >= 1; i--) if (c_wait[WID_W'(int'(q_c) + i)]) g_c = WID_W'(int'(q_c) + i);
    end
    wire [4:0]            n_op = q_mem ? c_op[g_c] : in_op;
    wire [NT-1:0][31:0]   n_a  = q_mem ? g_ca : eff;
    wire [NT-1:0][31:0]   n_d  = q_mem ? g_cd : in_wdata;
    always_ff @(posedge clk) if (q_mem || q_byp) begin
        q_c <= q_mem ? g_c : in_w; q_a <= n_a; q_sm <= q_mem ? c_sm[g_c] : esm;
        q_st <= n_op[3]; q_am <= n_op[4]; q_amo <= q_mem ? c_amo[g_c] : in_amo;
        if (n_op[3] || n_op[4])
            for (int l = 0; l < NT; l++)
                case (n_op[1:0] & {2{n_op[3]}})
                    2'd0:    begin q_d[l] <= n_op[3] ? {4{n_d[l][7:0]}} : n_d[l]; q_be[l] <= 4'b0001 << n_a[l][1:0]; end
                    2'd1:    begin q_d[l] <= {2{n_d[l][15:0]}}; q_be[l] <= n_a[l][1] ? 4'b1100 : 4'b0011; end
                    default: begin q_d[l] <= n_d[l]; q_be[l] <= 4'hF; end
                endcase
    end

    // =====================================================================
    // G: líder = menor lane pendente; grupo = mesma linha e espaço
    // =====================================================================
    function automatic logic [NT-1:0] lowest(input logic [NT-1:0] x);
        logic [NT-1:0] p;
        p = x << 1;
        for (int i = 1; i < NT; i = i * 2) p |= p << i;
        return x & ~p;
    endfunction
    function automatic logic [NT-1:0] highest(input logic [NT-1:0] x);
        logic [NT-1:0] p;
        p = x >> 1;
        for (int i = 1; i < NT; i = i * 2) p |= p >> i;
        return x & ~p;
    endfunction
    wire  [NT-1:0]        g_ld = lowest(q_pend);
    logic [NT-1:0]        g_grp;
    logic [31:0]          g_addr;
    logic                 g_sm;
    always_comb begin
        g_addr = '0;
        for (int l = 0; l < NT; l++) g_addr |= {32{g_ld[l]}} & q_a[l];
        g_sm = |(g_ld & q_sm);
        for (int l = 0; l < NT; l++)
            g_grp[l] = q_am ? g_ld[l] : q_pend[l] && (q_sm[l] == g_sm) && (q_a[l][31:6] == g_addr[31:6]);
    end
    assign q_last = ((q_pend & ~g_grp) == 0);
    wire   g_wr   = q_st || q_am;
    assign g_go   = q_v && t_rdy && (g_wr || !w_v);

    // =====================================================================
    // W: linha de escrita (numa colisão vale a lane maior)
    // =====================================================================
    logic [WID_W-1:0]     w_c;
    logic [NT-1:0]        w_grp;
    logic [NT-1:0][31:0]  w_d;
    logic [NT-1:0][3:0]   w_be, w_wo;
    logic [31:0]          w_addr;
    logic                 w_sm, w_am;
    amo_op_t              w_amo;
    logic [511:0]         w_wd;
    logic [63:0]          w_wm;
    always_ff @(posedge clk) if (g_go && g_wr) begin
        w_c <= q_c; w_grp <= g_grp; w_d <= q_d; w_be <= q_be; w_addr <= g_addr; w_sm <= g_sm; w_am <= q_am; w_amo <= q_amo;
        for (int l = 0; l < NT; l++) w_wo[l] <= q_a[l][5:2];
    end
    always_comb begin
        logic [LNT-1:0] ln;
        w_wd = '0; w_wm = '0; ln = '0;
        for (int w = 0; w < 16; w++) for (int b = 0; b < 4; b++) begin
            logic [NT-1:0] h;
            for (int l = 0; l < NT; l++) h[l] = w_grp[l] && w_be[l][b] && (w_wo[l] == 4'(w));
            w_wm[w*4 + b] = |h && !w_am;
            h = highest(h);
            for (int l = 0; l < NT; l++) w_wd[(w*4 + b)*8 +: 8] |= {8{h[l]}} & w_d[l][b*8 +: 8];
        end
        if (w_am) begin                                    // {núcleo, warp, lane} e operando na palavra 0
            w_wd[47:0] = '0;
            for (int l = 0; l < NT; l++) begin
                ln |= {LNT{w_grp[l]}} & LNT'(l);
                w_wd[31:0] |= {32{w_grp[l]}} & w_d[l];
            end
            w_wd[47:32] = 16'({16'(CORE_ID), w_c, ln});
        end
    end

    // =====================================================================
    // T: tags da D$, pedidos ao L2 e SMEM
    // =====================================================================
    logic              t_v, t_sm, t_st, t_am, t_go;
    logic [WID_W-1:0]  t_c;
    logic [NT-1:0]     t_grp;
    logic [31:0]       t_addr;
    amo_op_t           t_amo;
    logic [511:0]      t_wd;
    logic [63:0]       t_wm;

    logic [WAYS-1:0][25-IW:0] t_tags, f_tags;              // etiquetas do conjunto consultado em T e em F
    logic [WAYS-1:0]   val  [SETS];
    logic [WW-1:0]     rr   [SETS];

    // faltas e AMOs em voo
    logic [NM-1:0]     m_v, m_am, m_keep;                  // m_keep: a linha pode ser instalada
    logic [25:0]       m_ln  [NM];
    logic [WID_W-1:0]  m_c   [NM];
    logic [NT-1:0]     m_grp [NM];
    logic              m_free;
    logic [MW-1:0]     m_id;
    always_comb begin
        m_free = 1'b0; m_id = '0;
        for (int i = NM - 1; i >= 0; i--) if (!m_v[i]) begin m_free = 1'b1; m_id = MW'(i); end
    end

    // índice com XOR: estruturas com passo potência de 2 (ex.: pilhas dos warps) se espalham
    function automatic logic [IW-1:0] cidx(input logic [25:0] a);
        return a[0 +: IW] ^ a[IW +: IW];
    endfunction
    function automatic logic [WW:0] lookup(input logic [25:0] a, input logic [WAYS-1:0] v, input logic [WAYS-1:0][25-IW:0] t);
        for (int w = 0; w < WAYS; w++) if (v[w] && t[w] == a[25:IW]) return {1'b1, WW'(w)};
        return '0;
    endfunction
    wire [25:0]   t_ln  = t_addr[31:6];
    wire [IW-1:0] t_ix  = cidx(t_ln);
    wire [WW:0]   t_lk  = lookup(t_ln, val[t_ix], t_tags);
    wire          t_hit = t_lk[WW];
    wire          t_ld  = !t_st && !t_am;
    wire          t_all = &t_wm;                           // store da linha inteira: aloca
    wire [WW-1:0] t_way = t_hit ? t_lk[WW-1:0] : rr[t_ix];

    logic         d_v, d_rdy;
    logic         f_v, f_inst;                             // preenchimento registrado
    logic [IW-1:0] f_ix;
    always_comb begin
        t_go = 1'b0; mreq_valid = 1'b0; mreq = '0;
        mreq.addr = t_am ? {t_addr[31:2], 2'b0} : {t_addr[31:6], 6'b0};
        mreq.amo_op = t_amo; mreq.wdata = t_wd; mreq.wmask = t_wm;
        if (t_v) begin
            if (t_sm) t_go = t_st || d_rdy;
            else if (t_st) begin                           // a SRAM fica com o preenchimento, se houver
                mreq_valid = !f_inst; mreq.we = 1'b1; t_go = mreq_valid && mreq_ready;
            end else if (t_ld && t_hit)                    // a via pode estar sendo substituída neste ciclo
                t_go = d_rdy && !(f_inst && f_ix == t_ix && rr[f_ix] == t_way);
            else begin
                // um AMO não pode cruzar com a instalação da linha (deixaria o valor antigo na cache)
                mreq_valid = m_free && !(t_am && f_inst); mreq.amo = t_am; mreq.tag = TAG_W'({m_id, 1'b1});
                t_go = mreq_valid && mreq_ready;
            end
        end
    end
    assign t_rdy = !t_v || t_go;
    wire t_wr   = t_go && t_st && !t_sm;
    wire t_miss = t_go && !t_sm && (t_am || (t_ld && !t_hit));
    wire t_rdd  = t_go && t_ld && !t_sm && t_hit;          // lê a SRAM
    wire t_rds  = t_go && t_ld && t_sm;

    // =====================================================================
    // F: chegada de linha do L2 (instala e entrega às lanes)
    // =====================================================================
    logic [MW-1:0]    f_id;
    logic [511:0]     f_data;
    assign f_ix = cidx(m_ln[f_id]);
    wire  [WW:0]      f_lk = lookup(m_ln[f_id], val[f_ix], f_tags);
    assign f_inst = f_v && !m_am[f_id] && m_keep[f_id] && !f_lk[WW];

    wire   t_new = t_wr && !t_hit && t_all;                 // nunca junto com f_inst (o store espera)
    krypton_rf_1w #(.DEPTH(SETS), .W(WAYS * (26 - IW)), .WE_W(26 - IW), .NR(2)) u_tag (
        .clk(clk), .we(f_inst ? WAYS'(1) << rr[f_ix] : t_new ? WAYS'(1) << t_way : '0),
        .wa(f_inst ? f_ix : t_ix), .wd({WAYS{f_inst ? m_ln[f_id][25:IW] : t_ln[25:IW]}}),
        .ra({f_ix, t_ix}), .rd({f_tags, t_tags}));

    logic [511:0] dc_rd, sm_rd;
    krypton_ram_1r1w #(.DEPTH(SETS * WAYS), .W(512), .WE_W(8)) u_data (
        .clk(clk), .re(t_rdd), .ra({t_ix, t_way}), .rd(dc_rd),
        .we(f_inst ? '1 : (t_wr && (t_hit || t_all)) ? t_wm : '0),
        .wa(f_inst ? {f_ix, rr[f_ix]} : {t_ix, t_way}), .wd(f_inst ? f_data : t_wd));
    krypton_ram_1r1w #(.DEPTH(SM_LINES), .W(512), .WE_W(8)) u_smem (
        .clk(clk), .re(t_rds), .ra(t_addr[6 +: SM_IDX]), .rd(sm_rd),
        .we((t_go && t_sm && t_st) ? t_wm : '0), .wa(t_addr[6 +: SM_IDX]), .wd(t_wd));

    // =====================================================================
    // D: alinhamento (o preenchimento tem prioridade; o acerto espera um ciclo)
    // =====================================================================
    logic              d_sm;
    logic [WID_W-1:0]  d_c;
    logic [NT-1:0]     d_grp;
    assign d_rdy = !d_v || !f_v;
    wire               x_v   = f_v || d_v;
    wire [WID_W-1:0]   x_c   = f_v ? m_c[f_id] : d_c;
    wire [NT-1:0]      x_grp = f_v ? m_grp[f_id] : d_grp;
    wire               x_am  = f_v && m_am[f_id];
    wire [511:0]       x_ln  = f_v ? f_data : d_sm ? sm_rd : dc_rd;
    logic [NT-1:0][31:0] x_d;
    always_comb for (int l = 0; l < NT; l++) begin
        logic [31:0] w;
        logic [15:0] h;
        logic [7:0]  y;
        w = x_ln[x_off[l][5:2]*32 +: 32];
        h = x_off[l][1] ? w[31:16] : w[15:0];
        y = x_off[l][0] ? h[15:8] : h[7:0];
        case (c_op[x_c][1:0])
            2'd0:    x_d[l] = {{24{y[7]  && !c_op[x_c][2]}}, y};
            2'd1:    x_d[l] = {{16{h[15] && !c_op[x_c][2]}}, h};
            default: x_d[l] = w;
        endcase
        if (x_am) x_d[l] = x_ln[31:0];
    end

    // arrays dos contextos (uma linha por warp)
    logic [NT-1:0][5:0] eoff;
    always_comb for (int l = 0; l < NT; l++) eoff[l] = eff[l][5:0];
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32)) u_caddr (.clk(clk), .we((in_fire && !q_byp) ? in_mask : '0), .wa(in_w), .wd(eff),
        .ra(g_c), .rd(g_ca));
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 6), .WE_W(6)) u_coff (.clk(clk), .we(in_fire ? in_mask : '0), .wa(in_w), .wd(eoff),
        .ra(x_c), .rd(x_off));
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32)) u_cdata (.clk(clk), .we((in_fire && !q_byp && (in_op[3] || in_op[4])) ? in_mask : '0),
        .wa(in_w), .wd(in_wdata), .ra(g_c), .rd(g_cd));
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32)) u_cres (.clk(clk), .we(x_v ? x_grp : '0), .wa(x_c), .wd(x_d),
        .ra(out_w), .rd(out_data));

    // =====================================================================
    // Conclusão
    // =====================================================================
    logic [WID_W-1:0] o_last;
    logic [NW-1:0]    c_done;
    logic [15:0]      wr_cnt;
    always_comb begin
        for (int c = 0; c < NW; c++) c_done[c] = c_v[c] && !c_fence[c] && !c_wait[c] && !(q_v && q_c == WID_W'(c)) && c_cnt[c] == 0;
        out_valid = |c_done; out_w = o_last;
        for (int i = NW; i >= 1; i--) if (c_done[WID_W'(int'(o_last) + i)]) out_w = WID_W'(int'(o_last) + i);
    end
    assign out_mask = c_mask[out_w]; assign out_rd = c_rd[out_w]; assign out_wb = c_wb[out_w];
    assign warp_busy = c_v;
    assign busy     = (c_v != 0) || (wr_cnt != 0);
    wire   fence_ok = any_fence && ((c_v & ~c_fence) == 0) && !t_v && (wr_cnt == 0);
    wire   w_ack    = mrsp_valid && !mrsp.tag[0];

    always_ff @(posedge clk) begin
        if (in_fire) begin
            c_mask[in_w] <= in_mask; c_op[in_w] <= in_op; c_amo[in_w] <= in_amo; c_rd[in_w] <= in_rd;
            c_wb[in_w] <= in_wb; c_sm[in_w] <= esm;
        end
        if (t_rdy && w_v) begin
            t_c <= w_c; t_grp <= w_grp; t_addr <= w_addr; t_sm <= w_sm; t_st <= !w_am; t_am <= w_am;
            t_amo <= w_amo; t_wd <= w_wd; t_wm <= w_wm;
        end else if (g_go && !g_wr) begin
            t_c <= q_c; t_grp <= g_grp; t_addr <= g_addr; t_sm <= g_sm; t_st <= 1'b0; t_am <= 1'b0;
        end
        if (t_rdd || t_rds) begin d_sm <= t_sm; d_c <= t_c; d_grp <= t_grp; end
        if (t_miss) begin m_ln[m_id] <= t_ln; m_c[m_id] <= t_c; m_grp[m_id] <= t_grp; end
        if (mrsp_valid && mrsp.tag[0]) begin f_id <= mrsp.tag[1 +: MW]; f_data <= mrsp.rdata; end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            c_v <= '0; c_fence <= '0; t_v <= 1'b0; d_v <= 1'b0; f_v <= 1'b0; m_v <= '0; m_am <= '0; m_keep <= '0;
            q_v <= 1'b0; q_pend <= '0; w_v <= 1'b0; c_wait <= '0; o_last <= '0; wr_cnt <= '0; inval_done <= 1'b0; perf_hits <= '0; perf_misses <= '0;
            for (int c = 0; c < NW; c++) c_cnt[c] <= '0;
            for (int s = 0; s < SETS; s++) begin val[s] <= '0; rr[s] <= '0; end
        end else begin
            if (out_fire) begin c_v[out_w] <= 1'b0; o_last <= out_w; end
            for (int c = 0; c < NW; c++) begin
                logic i, e;
                i = g_go && q_c == WID_W'(c);
                // um store termina em T; loads e AMOs, em D (nunca os dois do mesmo contexto num ciclo:
                // cada contexto tem uma só instrução)
                e = (x_v && x_c == WID_W'(c)) || (t_go && t_st && t_c == WID_W'(c));
                c_cnt[c] <= c_cnt[c] + (LNT+2)'(i) - (LNT+2)'(e);
            end
            if (in_fire) begin
                c_v[in_w] <= 1'b1; c_fence[in_w] <= (in_op == LSU_FENCE);
                if (in_acc && !q_byp) c_wait[in_w] <= 1'b1;
            end
            if (q_free) q_v <= q_mem || q_byp;
            if (q_mem) begin q_pend <= c_mask[g_c]; c_wait[g_c] <= 1'b0; end
            else if (q_byp) q_pend <= in_mask;
            else if (g_go) q_pend <= q_pend & ~g_grp;
            if (t_rdy) begin w_v <= g_go && g_wr; t_v <= w_v || (g_go && !g_wr); end
            if (d_rdy) d_v <= t_rdd || t_rds;
            f_v <= mrsp_valid && mrsp.tag[0];

            // faltas em voo
            if (f_v) m_v[f_id] <= 1'b0;
            if (t_wr || (t_go && t_am))
                for (int i = 0; i < NM; i++) if (m_ln[i] == t_ln) m_keep[i] <= 1'b0;
            if (t_miss) begin m_v[m_id] <= 1'b1; m_am[m_id] <= t_am; m_keep[m_id] <= !t_am; end

            // tags
            if (f_inst) begin val[f_ix][rr[f_ix]] <= 1'b1; rr[f_ix] <= rr[f_ix] + 1'b1; end
            if (t_new) begin val[t_ix][t_way] <= 1'b1; rr[t_ix] <= rr[t_ix] + 1'b1; end
            if (t_go && t_am && t_hit) val[t_ix][t_way] <= 1'b0;
            if (fence_ok) c_fence <= '0;
            if (fence_ok || inval_req) for (int s = 0; s < SETS; s++) val[s] <= '0;
            inval_done <= inval_req && !busy;

            wr_cnt <= wr_cnt + 16'(t_wr) - 16'(w_ack);
            if (t_rdd) perf_hits <= perf_hits + 1;
            if (t_miss && !t_am) perf_misses <= perf_misses + 1;
        end
    end

`ifndef SYNTHESIS
    logic [31:0] pf_ins, pf_grp, pf_st, pf_tw, pf_full;
    always_ff @(posedge clk) begin
        if (!rst_n) begin pf_ins <= 0; pf_grp <= 0; pf_st <= 0; pf_tw <= 0; pf_full <= 0; end
        else begin
            if (in_fire) begin pf_ins <= pf_ins + 1; if (in_op[3]) pf_st <= pf_st + 1; end
            if (t_go) pf_grp <= pf_grp + 1;
            if (t_v && !t_go) pf_tw <= pf_tw + 1;
            if (in_valid && !in_ready) pf_full <= pf_full + 1;
        end
    end
    final if ($test$plusargs("krperf"))
        $display("perf lsu%0d: instr=%0d stores=%0d grupos=%0d T_parado=%0d contexto_ocupado=%0d dc_hit=%0d dc_miss=%0d",
                 CORE_ID, pf_ins, pf_st, pf_grp, pf_tw, pf_full, perf_hits, perf_misses);
`endif

endmodule
