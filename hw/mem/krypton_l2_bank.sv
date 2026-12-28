`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_l2_bank
 * @brief Banco do cache L2 compartilhado (write-back, write-allocate, não-bloqueante).
 *
 *  - Uma operação por ciclo: instalação de preenchimento > flush > replay > nova requisição.
 *  - Dois estágios: E1 consulta as etiquetas e decide; E2 usa os dados (SRAM síncrona, no
 *    máximo uma leitura e uma escrita por operação) e entrega resposta e write-back.
 *  - Faltas alocam um MSHR (um por requisição). Só a primeira falta de uma linha
 *    pede o preenchimento; as demais esperam. Quando a linha chega, todas as
 *    entradas dela ficam prontas e são re-executadas da mais antiga para a mais
 *    nova (matriz de idade) — a ordem entre acessos ao mesmo endereço é mantida.
 *  - Uma requisição nova que encontra MSHR válido da mesma linha entra na fila
 *    mesmo que a linha esteja presente (não ultrapassa as mais antigas).
 *  - Escrita de linha inteira em falta aloca sem buscar a linha da memória.
 *  - AMOs de 32 bits são executadas aqui, inclusive LR/SC: uma tabela de NRES
 *    reservas (palavra, thread); qualquer escrita na linha cancela a reserva.
 *    Um LR nunca despeja a reserva de outra thread (sem vaga, o SC dele apenas
 *    falha): a dona sempre chega ao SC, logo há progresso com qualquer número de
 *    threads. Reservas abandonadas expiram em 4 a 8 mil ciclos.
 *  - Fila de write-back: um preenchimento não é pedido enquanto a mesma linha
 *    estiver sendo escrita na memória (evita ler dado velho).
 *  - flush: grava todas as linhas sujas; com 'inval' também invalida.
 */
module krypton_l2_bank
    import krypton_pkg::*;
#(
    parameter int SIZE_KB = 64,
    parameter int WAYS    = 8,
    parameter int NMSHR   = 8,
    parameter int NB      = 4,
    parameter int PORT_W  = 4,
    parameter int NWB     = 4,
    parameter int BANK_ID = 0
)(
    input  wire                     clk,
    input  wire                     rst_n,

    input  wire                     req_valid,
    output logic                    req_ready,
    input  mreq_t                   req,
    input  wire  [PORT_W-1:0]       req_port,

    output logic                    rsp_valid,
    input  wire                     rsp_ready,
    output mrsp_t                   rsp,
    output logic [PORT_W-1:0]       rsp_port,

    output logic                    mrd_valid,
    input  wire                     mrd_ready,
    output logic [31:0]             mrd_addr,
    output logic [$clog2(NMSHR)-1:0] mrd_id,
    input  wire                     mrd_rsp_valid,
    output logic                    mrd_rsp_ready,
    input  wire  [$clog2(NMSHR)-1:0] mrd_rsp_id,
    input  wire  [511:0]            mrd_rsp_data,

    output logic                    mwr_valid,
    input  wire                     mwr_ready,
    output logic [31:0]             mwr_addr,
    output logic [511:0]            mwr_data,
    input  wire                     mwr_ack,

    input  wire                     flush_req,
    input  wire                     flush_inval,
    output logic                    flush_done,
    output logic                    busy,

    output logic [31:0]             perf_hits,
    output logic [31:0]             perf_misses
);
    localparam int LINES  = SIZE_KB * 1024 / LINE_BYTES;
    localparam int SETS   = LINES / WAYS;
    localparam int IDX_W  = $clog2(SETS);
    localparam int BNK_W  = $clog2(NB);
    localparam int TG_W   = 26 - BNK_W - IDX_W;
    localparam int WAY_W  = $clog2(WAYS);
    localparam int MID_W  = $clog2(NMSHR);
    localparam int WBQ_W  = $clog2(NWB);

    // ---------------------------------------------------------------------
    // Arrays
    // ---------------------------------------------------------------------
    logic [WAYS-1:0][TG_W-1:0] tags;     // etiquetas do conjunto da operação do ciclo
    logic [WAYS-1:0]   val_a   [SETS];
    logic [WAYS-1:0]   dirty_a [SETS];
    logic [WAY_W-1:0]  rr_a    [SETS];

    function automatic logic [IDX_W-1:0] f_idx(input logic [31:0] a); return a[6 + BNK_W +: IDX_W]; endfunction
    function automatic logic [TG_W-1:0]  f_tag(input logic [31:0] a); return a[31 -: TG_W]; endfunction
    function automatic logic [31:0] f_addr(input logic [TG_W-1:0] t, input logic [IDX_W-1:0] i);
        logic [31:0] a;
        a = '0;
        a[31 -: TG_W] = t;
        a[6 + BNK_W +: IDX_W] = i;
        a = a | (32'(BANK_ID) << 6);
        return a;
    endfunction

    // ---------------------------------------------------------------------
    // MSHRs
    // ---------------------------------------------------------------------
    logic [NMSHR-1:0]        m_v, m_rdy, m_need, m_out;
    logic [25:0]             m_line [NMSHR];
    mreq_t                   m_rq;                  // requisição do MSHR em replay
    logic [PORT_W-1:0]       m_port [NMSHR];
    logic [NMSHR-1:0]        m_older [NMSHR];   // m_older[i][j]: i é mais antiga que j

    // fila de entrada
    logic                    in_v;
    mreq_t                   in_q;
    logic [PORT_W-1:0]       in_p;

    // fila de resposta (4 entradas)
    mrsp_t                   rq_d [4];
    logic [PORT_W-1:0]       rq_p [4];
    logic [1:0]              rq_hd;
    logic [2:0]              rq_n;

    // buffer do preenchimento
    logic                    fb_v;
    logic [MID_W-1:0]        fb_id;
    logic [511:0]            fb_data;

    // fila de write-back
    logic [NWB-1:0]          wq_v, wq_sent;
    logic [31:0]             wq_a [NWB];
    logic [511:0]            wq_d [NWB];
    logic [WBQ_W-1:0]        wq_hd, wq_tl, wq_snd;
    logic [WBQ_W:0]          wq_n;

    // flush
    typedef enum logic [1:0] { FL_IDLE, FL_RUN, FL_DRAIN, FL_DONE } flst_t;
    flst_t                   fl_st;
    logic                    fl_act;
    logic [IDX_W+WAY_W:0]    fl_cnt;
    assign fl_act = (fl_st == FL_RUN);

    // ---------------------------------------------------------------------
    // Seleção da operação do ciclo
    // ---------------------------------------------------------------------
    // E2: operação em andamento nos dados (nunca para: E1 reserva o espaço nas filas)
    logic                    e2_wr, e2_amo, e2_rsp, e2_word, e2_wb;
    logic [63:0]             e2_mask;
    logic [511:0]            e2_data;
    logic [IDX_W+WAY_W-1:0]  e2_a;
    amo_op_t                 e2_aop;
    logic [3:0]              e2_wsel;
    logic                    e2_zero, e2_one;      // resposta constante (SC)
    logic [TAG_W-1:0]        e2_tag;
    logic [PORT_W-1:0]       e2_port;
    logic [31:0]             e2_wba;
    logic [511:0]            dq;                   // linha lida
    wire rq_space = (rq_n + 3'(e2_rsp) < 3'd4);
    wire wq_space = ((WBQ_W+2)'(wq_n) + (WBQ_W+2)'(e2_wb) < (WBQ_W+2)'(NWB));

    // entrada mais antiga pronta para replay
    logic             rp_v;
    logic [MID_W-1:0] rp_id;
    always_comb begin
        rp_v = 1'b0; rp_id = '0;
        for (int i = 0; i < NMSHR; i++) begin
            logic oldest;
            oldest = 1'b0;
            if (m_v[i] && m_rdy[i]) begin
                oldest = 1'b1;
                for (int j = 0; j < NMSHR; j++)
                    if (j != i && m_v[j] && m_rdy[j] && m_older[j][i]) oldest = 1'b0;
                if (oldest && !rp_v) begin rp_v = 1'b1; rp_id = MID_W'(i); end
            end
        end
    end

    // MSHR livre
    logic             fr_v;
    logic [MID_W-1:0] fr_id;
    always_comb begin
        fr_v = 1'b0; fr_id = '0;
        for (int i = NMSHR - 1; i >= 0; i--) if (!m_v[i]) begin fr_v = 1'b1; fr_id = MID_W'(i); end
    end

    typedef enum logic [2:0] { OP_NONE, OP_FILL, OP_FLUSH, OP_REPLAY, OP_NEW } op_t;
    op_t op;

    // vítima para o preenchimento
    logic [25:0]      fl_line;
    logic [IDX_W-1:0] fi_idx;
    logic [WAY_W-1:0] fi_way;
    logic             fi_dirty;
    assign fi_idx   = fl_line[BNK_W +: IDX_W];
    assign fi_way   = rr_a[fi_idx];
    assign fi_dirty = val_a[fi_idx][fi_way] && dirty_a[fi_idx][fi_way];

    // índice do flush
    logic [IDX_W-1:0] fs_idx;
    logic [WAY_W-1:0] fs_way;
    assign fs_idx = fl_cnt[WAY_W +: IDX_W];
    assign fs_way = fl_cnt[WAY_W-1:0];
    wire   fs_dirty = val_a[fs_idx][fs_way] && dirty_a[fs_idx][fs_way];

    always_comb begin
        op = OP_NONE;
        if (fb_v && (!fi_dirty || wq_space)) op = OP_FILL;
        else if (fl_act && (!fs_dirty || wq_space)) op = OP_FLUSH;
        else if (rp_v && rq_space) op = OP_REPLAY;
        else if (in_v && rq_space && fr_v && wq_space && !fl_act) op = OP_NEW;
    end

    // requisição em processamento
    mreq_t            cr;
    logic [PORT_W-1:0] cp;
    always_comb begin
        cr = (op == OP_REPLAY) ? m_rq : in_q;
        cp = (op == OP_REPLAY) ? m_port[rp_id] : in_p;
    end
    wire [IDX_W-1:0] c_idx = f_idx(cr.addr);
    wire [TG_W-1:0]  c_tag = f_tag(cr.addr);
    logic             c_hit;
    logic [WAY_W-1:0] c_way;
    always_comb begin
        c_hit = 1'b0; c_way = '0;
        for (int w = 0; w < WAYS; w++)
            if (val_a[c_idx][w] && tags[w] == c_tag) begin c_hit = 1'b1; c_way = WAY_W'(w); end
    end
    // conflito com MSHR da mesma linha (só para requisição nova)
    logic c_conf, c_fill_pend;
    always_comb begin
        c_conf = 1'b0; c_fill_pend = 1'b0;
        for (int i = 0; i < NMSHR; i++) begin
            if (m_v[i] && m_line[i] == cr.addr[31:6]) begin
                if (!(op == OP_REPLAY && MID_W'(i) == rp_id)) c_conf = 1'b1;
                if (!m_rdy[i] && (m_need[i] || m_out[i])) c_fill_pend = 1'b1;
            end
        end
    end
    wire c_full = (cr.wmask == 64'hFFFF_FFFF_FFFF_FFFF) && cr.we && !cr.amo;
    wire c_go_hit  = c_hit && !(op == OP_NEW && c_conf);
    wire c_alloc   = !c_hit && c_full && !c_conf;      // escrita de linha inteira em falta
    wire [WAY_W-1:0] a_way = rr_a[c_idx];
    wire a_dirty = val_a[c_idx][a_way] && dirty_a[c_idx][a_way];

    function automatic logic [31:0] amo_calc(input amo_op_t o, input logic [31:0] a, input logic [31:0] b);
        case (o)
            AMO_SWAP: return b;
            AMO_ADD:  return a + b;
            AMO_XOR:  return a ^ b;
            AMO_AND:  return a & b;
            AMO_OR:   return a | b;
            AMO_MIN:  return ($signed(a) < $signed(b)) ? a : b;
            AMO_MAX:  return ($signed(a) > $signed(b)) ? a : b;
            AMO_MINU: return (a < b) ? a : b;
            default:  return (a > b) ? a : b;
        endcase
    endfunction

    // ---------------------------------------------------------------------
    // Dados: a leitura sai em E1 (linha do acerto, ou vítima suja) e a escrita em E2
    // ---------------------------------------------------------------------
    logic                    d_re;
    logic [IDX_W+WAY_W-1:0]  d_ra;
    logic [63:0]             d_we;
    logic [511:0]            d_wd;
    wire  [31:0]             e2_old = dq[e2_wsel*32 +: 32];
    always_comb begin
        d_re = 1'b0; d_ra = {c_idx, c_go_hit ? c_way : a_way};
        case (op)
            OP_FILL:  begin d_re = fi_dirty; d_ra = {fi_idx, fi_way}; end
            OP_FLUSH: begin d_re = fs_dirty; d_ra = {fs_idx, fs_way}; end
            OP_REPLAY, OP_NEW:
                d_re = c_go_hit ? (cr.amo ? cr.amo_op != AMO_SC : !cr.we) : (c_alloc && a_dirty);
            default: ;
        endcase
        d_we = e2_wr ? e2_mask : '0;
        d_wd = e2_data;
        if (e2_amo) d_wd = {16{amo_calc(e2_aop, e2_old, e2_data[31:0])}};
    end
    krypton_ram_1r1w #(.DEPTH(SETS * WAYS), .W(512), .WE_W(8)) u_data (
        .clk(clk), .re(d_re), .ra(d_ra), .rd(dq), .we(d_we), .wa(e2_a), .wd(d_wd));

    wire [IDX_W-1:0] tg_ix = (op == OP_FILL) ? fi_idx : (op == OP_FLUSH) ? fs_idx : c_idx;
    wire             tg_new = (op == OP_REPLAY || op == OP_NEW) && c_alloc;
    krypton_rf_1w #(.DEPTH(SETS), .W(WAYS * TG_W), .WE_W(TG_W)) u_tag (
        .clk(clk), .we(op == OP_FILL ? WAYS'(1) << fi_way : tg_new ? WAYS'(1) << a_way : '0), .wa(tg_ix),
        .wd({WAYS{op == OP_FILL ? fl_line[25 -: TG_W] : c_tag}}), .ra(tg_ix), .rd(tags));
    krypton_rf_1w #(.DEPTH(NMSHR), .W($bits(mreq_t)), .WE_W($bits(mreq_t))) u_mshr (
        .clk(clk), .we(op == OP_NEW && !c_go_hit && !c_alloc), .wa(fr_id), .wd(in_q), .ra(rp_id), .rd(m_rq));

    // reservas de LR/SC
    localparam int NRES = 8;
    logic [NRES-1:0]         rs_v;
    logic [29:0]             rs_a [NRES];
    logic [15:0]             rs_h [NRES];
    logic [NRES-1:0]         rs_old;
    logic [11:0]             rs_tmr;
    logic                    sc_ok, lr_ok;
    logic [$clog2(NRES)-1:0] lr_id;
    always_comb begin
        sc_ok = 1'b0;
        for (int i = 0; i < NRES; i++)
            if (rs_v[i] && rs_a[i] == cr.addr[31:2] && rs_h[i] == cr.wdata[47:32]) sc_ok = 1'b1;
        // LR: a própria entrada da thread, senão uma livre
        lr_ok = 1'b0; lr_id = '0;
        for (int i = 0; i < NRES; i++) if (!rs_v[i]) begin lr_ok = 1'b1; lr_id = $clog2(NRES)'(i); end
        for (int i = 0; i < NRES; i++)
            if (rs_v[i] && rs_h[i] == cr.wdata[47:32]) begin lr_ok = 1'b1; lr_id = $clog2(NRES)'(i); end
    end

    // ---------------------------------------------------------------------
    // Saídas
    // ---------------------------------------------------------------------
    assign req_ready = !in_v || (op == OP_NEW);
    assign rsp_valid = (rq_n != 0);
    assign rsp       = rq_d[rq_hd];
    assign rsp_port  = rq_p[rq_hd];
    assign mrd_rsp_ready = !fb_v;

    // pedido de preenchimento: primeira entrada com need e sem write-back pendente da linha
    logic             fq_v;
    logic [MID_W-1:0] fq_id;
    always_comb begin
        fq_v = 1'b0; fq_id = '0;
        for (int i = NMSHR - 1; i >= 0; i--) begin
            logic haz;
            haz = 1'b0;
            for (int k = 0; k < NWB; k++) if (wq_v[k] && wq_a[k][31:6] == m_line[i]) haz = 1'b1;
            if (e2_wb && e2_wba[31:6] == m_line[i]) haz = 1'b1;
            if (m_v[i] && m_need[i] && !haz) begin fq_v = 1'b1; fq_id = MID_W'(i); end
        end
    end
    assign mrd_valid = fq_v;
    assign mrd_addr  = {m_line[fq_id], 6'b0};
    assign mrd_id    = fq_id;

    assign mwr_valid = wq_v[wq_snd] && !wq_sent[wq_snd];
    assign mwr_addr  = wq_a[wq_snd];
    assign mwr_data  = wq_d[wq_snd];

`ifndef SYNTHESIS
    logic [31:0] dbg_cyc;
    always_ff @(posedge clk) begin
        dbg_cyc <= dbg_cyc + 1;
        if ($test$plusargs("krdbg") && dbg_cyc[16:0] == 0 && dbg_cyc != 0)
            $display("   l2b%0d in_v=%0d m_v=%h rdy=%h need=%h out=%h fb_v=%0d rq_n=%0d wq_n=%0d op=%0d fl=%0d",
                     BANK_ID, in_v, m_v, m_rdy, m_need, m_out, fb_v, rq_n, wq_n, op, fl_st);
    end
`endif

    assign flush_done = (fl_st == FL_DONE);
    assign busy = in_v || (m_v != 0) || fb_v || e2_rsp || e2_wr || e2_wb || (wq_n != 0) || (rq_n != 0);

    // ---------------------------------------------------------------------
    // Sequencial
    // ---------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int s = 0; s < SETS; s++) begin val_a[s] <= '0; dirty_a[s] <= '0; rr_a[s] <= '0; end
            m_v <= '0; m_rdy <= '0; m_need <= '0; m_out <= '0;
            in_v <= 1'b0; rq_hd <= '0; rq_n <= '0; fb_v <= 1'b0;
            wq_v <= '0; wq_sent <= '0; wq_hd <= '0; wq_tl <= '0; wq_snd <= '0; wq_n <= '0;
            e2_wr <= 1'b0; e2_amo <= 1'b0; e2_rsp <= 1'b0; e2_wb <= 1'b0;
            fl_st <= FL_IDLE; fl_cnt <= '0; rs_v <= '0; rs_old <= '0; rs_tmr <= '0;
            perf_hits <= '0; perf_misses <= '0;
        end else begin
            rs_tmr <= rs_tmr + 1'b1;
            if (rs_tmr == '0) begin rs_v <= rs_v & ~rs_old; rs_old <= '1; end
            e2_wr <= 1'b0; e2_amo <= 1'b0; e2_rsp <= 1'b0; e2_wb <= 1'b0;

            // ---------------- entrada ----------------
            if (req_ready) begin
                in_v <= req_valid;
                if (req_valid) begin in_q <= req; in_p <= req_port; end
            end

            // ---------------- preenchimento chegando ----------------
            if (mrd_rsp_valid && mrd_rsp_ready) begin
                fb_v <= 1'b1; fb_id <= mrd_rsp_id; fl_line <= m_line[mrd_rsp_id]; fb_data <= mrd_rsp_data;
            end

            case (op)
                OP_FILL: begin
                    if (fi_dirty) begin
                        e2_wb  <= 1'b1;
                        e2_wba <= f_addr(tags[fi_way], fi_idx);
                    end
                    e2_wr <= 1'b1; e2_mask <= '1; e2_data <= fb_data; e2_a <= {fi_idx, fi_way};
                    val_a[fi_idx][fi_way]   <= 1'b1;
                    dirty_a[fi_idx][fi_way] <= 1'b0;
                    rr_a[fi_idx] <= fi_way + 1'b1;
                    fb_v <= 1'b0;
                    for (int i = 0; i < NMSHR; i++)
                        if (m_v[i] && m_line[i] == fl_line) begin
                            m_rdy[i] <= 1'b1; m_out[i] <= 1'b0; m_need[i] <= 1'b0;
                        end
                end
                OP_FLUSH: begin
                    if (fs_dirty) begin
                        e2_wb  <= 1'b1;
                        e2_wba <= f_addr(tags[fs_way], fs_idx);
                        dirty_a[fs_idx][fs_way] <= 1'b0;
                    end
                    if (flush_inval) val_a[fs_idx][fs_way] <= 1'b0;
                    fl_cnt <= fl_cnt + 1;
                    if (fl_cnt == (IDX_W+WAY_W+1)'(SETS * WAYS - 1)) fl_st <= FL_DRAIN;
                end
                OP_REPLAY, OP_NEW: begin
                    if (c_go_hit || c_alloc) begin
                        logic [WAY_W-1:0] wy;
                        logic             wr;
                        wy = c_go_hit ? c_way : a_way;
                        wr = cr.amo ? (cr.amo_op != AMO_LR && !(cr.amo_op == AMO_SC && !sc_ok)) : cr.we;
                        e2_rsp  <= 1'b1; e2_tag <= cr.tag; e2_port <= cp;
                        e2_word <= cr.amo; e2_wsel <= cr.addr[5:2];
                        e2_one  <= cr.amo && cr.amo_op == AMO_SC && !sc_ok;
                        e2_zero <= cr.amo ? cr.amo_op == AMO_SC : cr.we;
                        e2_a    <= {c_idx, wy};
                        e2_wr   <= wr;
                        e2_amo  <= cr.amo && cr.amo_op != AMO_SC && cr.amo_op != AMO_LR;
                        e2_aop  <= cr.amo_op;
                        e2_mask <= cr.amo ? 64'hF << {cr.addr[5:2], 2'b0} : cr.wmask;
                        if (cr.amo || cr.we) e2_data <= cr.amo ? {16{cr.wdata[31:0]}} : cr.wdata;
                        if (cr.amo && cr.amo_op == AMO_LR && lr_ok) begin
                            rs_v[lr_id] <= 1'b1; rs_a[lr_id] <= cr.addr[31:2];
                            rs_h[lr_id] <= cr.wdata[47:32]; rs_old[lr_id] <= 1'b0;
                        end
                        if (wr) begin
                            dirty_a[c_idx][wy] <= 1'b1;
                            for (int i = 0; i < NRES; i++) if (rs_a[i][29:4] == cr.addr[31:6]) rs_v[i] <= 1'b0;
                        end
                        if (c_alloc) begin
                            if (a_dirty) begin
                                e2_wb  <= 1'b1;
                                e2_wba <= f_addr(tags[a_way], c_idx);
                            end
                            val_a[c_idx][wy] <= 1'b1;
                            rr_a[c_idx] <= a_way + 1'b1;
                        end
                        if (op == OP_REPLAY) m_v[rp_id] <= 1'b0;
                        if (c_go_hit) perf_hits <= perf_hits + 1;
                    end else begin
                        // falta (ou conflito): vai para/continua no MSHR
                        logic [MID_W-1:0] id;
                        id = (op == OP_REPLAY) ? rp_id : fr_id;
                        m_v[id]    <= 1'b1;
                        m_rdy[id]  <= (op == OP_NEW) && c_conf && !c_fill_pend && c_hit;
                        m_need[id] <= !c_fill_pend && !((op == OP_NEW) && c_conf && c_hit);
                        m_out[id]  <= 1'b0;
                        m_line[id] <= cr.addr[31:6];
                        if (op == OP_NEW) begin
                            m_port[id] <= cp;
                            for (int j = 0; j < NMSHR; j++) begin
                                m_older[j][id] <= m_v[j];   // as válidas são mais antigas
                                m_older[id][j] <= 1'b0;
                            end
                        end
                        if (!c_hit) perf_misses <= perf_misses + 1;
                    end
                end
                default: ;
            endcase

            // pedido de preenchimento enviado
            if (mrd_valid && mrd_ready) begin
                m_need[fq_id] <= 1'b0;
                m_out[fq_id]  <= 1'b1;
            end

            // ---------------- fila de respostas ----------------
            begin
                logic pop;
                pop = rsp_valid && rsp_ready;
                if (e2_rsp) begin
                    rq_d[2'(rq_hd + rq_n[1:0])].tag   <= e2_tag;
                    rq_d[2'(rq_hd + rq_n[1:0])].rdata <= e2_one ? 512'd1 : e2_zero ? '0 : e2_word ? {480'b0, e2_old} : dq;
                    rq_p[2'(rq_hd + rq_n[1:0])] <= e2_port;
                end
                if (pop) rq_hd <= rq_hd + 1;
                rq_n <= rq_n + (e2_rsp ? 3'd1 : 3'd0) - (pop ? 3'd1 : 3'd0);
            end

            // ---------------- fila de write-back ----------------
            begin
                logic snd, ack;
                snd = mwr_valid && mwr_ready;
                ack = mwr_ack;
                if (e2_wb) begin
                    wq_v[wq_tl] <= 1'b1; wq_sent[wq_tl] <= 1'b0;
                    wq_a[wq_tl] <= e2_wba; wq_d[wq_tl] <= dq;
                    wq_tl <= wq_tl + 1'b1;
                end
                if (snd) begin wq_sent[wq_snd] <= 1'b1; wq_snd <= wq_snd + 1'b1; end
                if (ack) begin wq_v[wq_hd] <= 1'b0; wq_hd <= wq_hd + 1'b1; end
                wq_n <= wq_n + (e2_wb ? 1 : 0) - (ack ? 1 : 0);
            end

            // ---------------- flush ----------------
            case (fl_st)
                FL_IDLE:  if (flush_req && !in_v && m_v == 0 && !fb_v) begin fl_st <= FL_RUN; fl_cnt <= '0; end
                FL_DRAIN: if (wq_n == 0 && !e2_wb) fl_st <= FL_DONE;
                FL_DONE:  if (!flush_req) fl_st <= FL_IDLE;
                default: ;
            endcase
        end
    end

endmodule
