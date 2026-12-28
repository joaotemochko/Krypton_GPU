`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_core
 * @brief Núcleo de shader Krypton: SIMT RV32IMAF + extensões Krypton.
 *
 *  Pipeline (até 2 instruções de warp por ciclo):
 *   SCHED  escolhe um warp pronto (round-robin) e busca a partir do PC do grupo
 *          de threads ativo; o warp fica travado até a decodificação (instruções
 *          comuns) ou até a resolução (desvios, saltos, EXIT, BAR, CSR).
 *   FETCH  I$ (acerto em 1 ciclo): até 2 instruções consecutivas da mesma linha
 *          quando o warp está convergido.
 *   DECODE decodifica e enfileira no buffer de instruções do warp (4 entradas).
 *   ISSUE  dois escalonadores independentes, um para os warps pares e outro para
 *          os ímpares, cada um com seu banco de registradores (3 leituras e 1
 *          escrita): a emissão dupla não exige mais portas por banco.
 *   DISP   entrega à unidade funcional: ALU, MUL, DIV, FPU, FDIV/FSQRT, LSU, SFU,
 *          TEX. Se os dois escalonadores querem a mesma unidade, eles se alternam.
 *   WB     um resultado por ciclo em cada banco de registradores.
 *
 *  Pontos de reconvergência: KR.FRAG e KR.BAR só executam com todas as threads
 *  vivas do warp no mesmo PC. Um grupo parcial que chega a eles fica "estacionado"
 *  até as demais chegarem (se nenhuma outra puder avançar, o grupo estacionado de
 *  menor PC executa assim mesmo, garantindo progresso).
 *
 *  Divergência: cada thread tem seu próprio PC. O warp sempre executa o grupo de
 *  threads vivas com o MENOR PC (min-PC). Para código estruturado (como o gerado
 *  pelo GCC) isso reconverge automaticamente nos pontos de junção, sem
 *  instruções especiais de split/join.
 */
module krypton_core
    import krypton_pkg::*;
    import krypton_fp_pkg::*;
#(
    parameter int CORE_ID   = 0,
    parameter int NC        = 1,
    parameter int NW        = 8,
    parameter int NT        = 8,
    parameter int ICACHE_KB = 16,
    parameter int DCACHE_KB = 16,
    parameter int SMEM_KB   = 16
)(
    input  wire                   clk,
    input  wire                   rst_n,

    // configuração
    input  wire  [31:0]           cfg_local_base,
    input  wire  [4:0]            cfg_stack_log2,
    input  wire                   inval_req,       // invalida I$/D$ (com o núcleo ocioso)
    output logic                  inval_done,

    // lançamento de warps (dispatcher)
    input  wire                   launch_valid,
    input  wire  [$clog2(NW)-1:0] launch_wid,
    input  wire  [31:0]           launch_pc,
    input  wire  [NT-1:0]         launch_mask,
    input  wire  [31:0]           launch_args,
    input  wire  [31:0]           launch_group,
    input  wire  [31:0]           launch_gbase,
    input  wire  [31:0]           launch_lbase,
    input  wire  [31:0]           launch_gsize,
    input  wire  [31:0]           launch_ngroups,
    input  wire  [$clog2(NW)-1:0] launch_bar_id,
    input  wire  [$clog2(NW):0]   launch_bar_cnt,
    output logic [NW-1:0]         warp_busy,
    output logic                  idle,

    // portas de memória (I$ e D$)
    output logic                  ic_mreq_valid,
    input  wire                   ic_mreq_ready,
    output mreq_t                 ic_mreq,
    input  wire                   ic_mrsp_valid,
    input  mrsp_t                 ic_mrsp,
    output logic                  dc_mreq_valid,
    input  wire                   dc_mreq_ready,
    output mreq_t                 dc_mreq,
    input  wire                   dc_mrsp_valid,
    input  mrsp_t                 dc_mrsp,

    // textura
    output logic                  tex_req_valid,
    input  wire                   tex_req_ready,
    output logic [$clog2(NW)-1:0] tex_req_w,
    output logic [5:0]            tex_req_rd,
    output logic [NT-1:0]         tex_req_mask,
    output logic [4:0]            tex_req_op,
    output logic [NT-1:0][31:0]   tex_req_u,
    output logic [NT-1:0][31:0]   tex_req_v,
    output logic [NT-1:0][31:0]   tex_req_desc,
    input  wire                   tex_rsp_valid,
    output logic                  tex_rsp_ready,
    input  wire  [$clog2(NW)-1:0] tex_rsp_w,
    input  wire  [5:0]            tex_rsp_rd,
    input  wire  [NT-1:0]         tex_rsp_mask,
    input  wire  [NT-1:0][31:0]   tex_rsp_data,

    // fragmentos (rasterizador)
    input  wire                   frag_avail,      // um KR.FRAG seria atendido agora
    output logic                  frag_req_valid,
    output logic [$clog2(NW)-1:0] frag_req_w,
    output logic [NT-1:0]         frag_req_mask,
    input  wire                   frag_req_ready,
    input  wire  [NT-1:0][31:0]   frag_pos,
    input  wire  [NT-1:0][31:0]   frag_l1,
    input  wire  [NT-1:0][31:0]   frag_l2,
    input  wire  [NT-1:0][31:0]   frag_z,
    input  wire  [NT-1:0][31:0]   frag_tri,

    // ROP
    output logic                  rop_valid,
    output logic [$clog2(NW)-1:0] rop_w,
    input  wire  [NW-1:0][NT-1:0] rop_pend,
    output logic [NT-1:0]         rop_mask,
    output logic [NT-1:0][31:0]   rop_pos,
    output logic [NT-1:0][31:0]   rop_color,
    output logic [NT-1:0][31:0]   rop_depth,

    // erros (instrução ilegal)
    output logic                  err_valid,
    output logic [31:0]           err_pc,
    output logic [31:0]           err_instr,
    output logic [$clog2(NW)-1:0] err_w,
    input  wire                   err_clear,

    // desempenho
    output logic [31:0]           perf_instrs,
    output logic [31:0]           perf_active_cycles,
    output logic [31:0]           perf_ic_miss,
    output logic [31:0]           perf_dc_miss
);
    localparam int WID_W    = $clog2(NW);
    localparam int SMEM_SLC = SMEM_KB * 1024 / NW;   // bytes de SMEM por warp

    // =====================================================================
    // Tipos internos
    // =====================================================================
    typedef struct packed {
        logic [NT-1:0]  mask;
        logic [31:0]    pc;
        logic [31:0]    instr;
        dec_t           d;
    } ibe_t;

    typedef struct packed {
        logic [WID_W-1:0]    w;
        logic [NT-1:0]       mask;
        logic [31:0]         pc;
        logic [31:0]         instr;
        dec_t                d;
        logic [2:0]          rm;
        logic [NT-1:0][31:0] a;
        logic [NT-1:0][31:0] b;
        logic [NT-1:0][31:0] c;
    } ex_t;

    typedef struct packed {
        logic [WID_W-1:0]    w;
        logic [NT-1:0]       mask;
        logic [5:0]          rd;
        logic                wb;
        logic [NT-1:0][31:0] data;
    } wb_t;

    // =====================================================================
    // Estado dos warps
    // =====================================================================
    logic [NW-1:0]        w_active, w_lock, w_barw;
    logic [NT-1:0]        w_park   [NW];   // threads estacionadas num ponto de reconvergência
    logic [NT-1:0]        w_barm   [NW];   // threads esperando na barreira
    logic [NT-1:0]        w_alive  [NW];
    logic [NT-1:0][31:0]  w_tpc    [NW];
    logic [31:0]          w_pc     [NW];
    logic [NT-1:0]        w_gmask  [NW];
    logic [4:0]           w_infl   [NW];
    logic [2:0]           w_ibc    [NW];   // buffer + busca em voo (reserva 2 por busca)
    logic [2:0]           w_frm    [NW];
    logic [NT-1:0][4:0]   w_fflags [NW];   // acumulado por thread
    logic [63:0]          w_sb     [NW];
    logic [31:0]          w_args [NW], w_group [NW], w_gbase [NW], w_lbase [NW], w_gsize [NW], w_ngroups [NW];
    logic [WID_W-1:0]     w_bar_id [NW];
    logic [WID_W:0]       w_bar_cnt[NW];

    ibe_t                 ib    [NW][4];
    logic [1:0]           ib_hd [NW];
    logic [2:0]           ib_n  [NW];

    logic [WID_W:0]       bar_arr [NW];

    // registradores por lane para o fragmento corrente
    logic [NT-1:0][31:0]  fr_l1, fr_l2, fr_z, fr_tri, fr_zr; // último KR.FRAG do warp em xs (fr_zr: em sf_x)

    logic [63:0]          cyc, instret;
    logic [1:0]           iss_cnt;


    // =====================================================================
    // Utilitários
    // =====================================================================
    function automatic logic [WID_W:0] rr_pick(input logic [NW-1:0] req, input logic [WID_W-1:0] last);
        // retorna {encontrado, índice}
        for (int i = 1; i <= NW; i++) begin
            int k;
            k = (int'(last) + i) % NW;
            if (req[k]) return {1'b1, WID_W'(k)};
        end
        return '0;
    endfunction

    // =====================================================================
    // SCHED + FETCH
    // =====================================================================
    logic [NW-1:0]     sch_req;
    logic [WID_W:0]    sch_pick;
    logic [WID_W-1:0]  sch_last;
    logic              ic_req_valid, ic_req_ready;
    logic [WID_W-1:0]  sw;

    always_comb begin
        for (int w = 0; w < NW; w++)
            sch_req[w] = w_active[w] && !w_lock[w] && (w_alive[w] != 0) && (w_ibc[w] <= 3'd2);
        sch_pick = rr_pick(sch_req, sch_last);
    end
    assign sw           = sch_pick[WID_W-1:0];
    assign ic_req_valid = sch_pick[WID_W] && !inval_req;
    wire   sch_fire     = ic_req_valid && ic_req_ready;

    localparam int FMETA_W = WID_W + NT + 32;
    logic                ic_rsp_valid;
    logic [1:0][31:0]    ic_rsp_data;
    logic [FMETA_W-1:0]  ic_rsp_meta;
    logic [31:0]         ic_hits, ic_misses;

    // invalidação: um pedido para cada cache
    logic inv_ic_done, inv_dc_done;

    krypton_icache #(.SIZE_KB(ICACHE_KB), .WAYS(2), .META_W(FMETA_W)) u_icache (
        .clk(clk), .rst_n(rst_n),
        .req_valid(ic_req_valid), .req_ready(ic_req_ready), .inval(inval_req && !inv_ic_done),
        .req_addr(w_pc[sw]), .req_meta({sw, w_gmask[sw], w_pc[sw]}),
        .rsp_valid(ic_rsp_valid), .rsp_data(ic_rsp_data), .rsp_meta(ic_rsp_meta),
        .mreq_valid(ic_mreq_valid), .mreq_ready(ic_mreq_ready), .mreq(ic_mreq),
        .mrsp_valid(ic_mrsp_valid), .mrsp(ic_mrsp),
        .perf_hits(ic_hits), .perf_misses(ic_misses)
    );

    // DECODE (até 2 instruções por busca)
    logic [WID_W-1:0] fw;
    logic [NT-1:0]    fmask;
    logic [31:0]      fpc, finstr [2];
    dec_t             fdec [2];
    logic             fpair;
    assign {fw, fmask, fpc} = ic_rsp_meta;
    assign finstr[0] = ic_rsp_data[0];
    assign finstr[1] = ic_rsp_data[1];
    always_comb begin
        for (int i = 0; i < 2; i++) begin
            fdec[i] = decode(finstr[i]);
            if (fdec[i].illegal) begin
                // instrução ilegal: registra o erro e termina as threads
                fdec[i].fu   = FU_SFU;
                fdec[i].op   = SFU_EXIT;
                fdec[i].ctrl = 1'b1;
                fdec[i].wb   = 1'b0;
                fdec[i].use_rs1 = 0; fdec[i].use_rs2 = 0; fdec[i].use_rs3 = 0;
            end
        end
        // a segunda só acompanha se o warp está convergido: nenhuma outra thread pode
        // estar esperando no PC dela
        fpair = (fpc[5:2] != 4'd15) && !fdec[0].ctrl && (fmask == w_alive[fw]);
    end
    wire dec_adv  = ic_rsp_valid && !(fpair ? fdec[1].ctrl : fdec[0].ctrl);
    wire dec_hold = ic_rsp_valid && fpair && fdec[1].ctrl;     // PC para na 2ª instrução

    // =====================================================================
    // ISSUE
    // =====================================================================
    logic [NW-1:0]    iss_req;
    logic [1:0]       iss_ok, iss_fire;
    logic [WID_W-1:0] iss_last [2], iw [2];
    logic [1:0]       disp_valid, disp_go;
    ex_t              disp [2];
    ibe_t             ih [2];
    logic [NUM_FU-1:0] fu_ready, fu_go, fu_sel;
    logic [NUM_FU-1:0][1:0] fu_gnt;          // escalonador atendido por unidade
    logic             disp_pri;
    logic [NW-1:0]    lsu_wbusy;
    typedef enum logic [1:0] { SF_IDLE, SF_FRAG, SF_ROP } sfst_t;
    sfst_t            sf_st;
    logic             hold_fds, hold_tex, hold_frag;

    function automatic logic hazard(input dec_t d, input logic [63:0] sb);
        return (d.use_rs1 && sb[d.rs1]) || (d.use_rs2 && sb[d.rs2]) ||
               (d.use_rs3 && sb[d.rs3]) || (d.wb && sb[d.rd]);
    endfunction
    // leitura/escrita de fflags e barreira: só com todas as operações anteriores concluídas
    function automatic logic needs_drain(input dec_t d);
        return d.fu == FU_SFU && (d.op == SFU_CSRRW || d.op == SFU_CSRRS || d.op == SFU_CSRRC) &&
               (d.csr == CSR_FFLAGS || d.csr == CSR_FCSR) ||
               d.fu == FU_SFU && d.op == SFU_BAR;    // barreira: acessos à memória anteriores já visíveis
    endfunction

    // Só emite o que a unidade pode aceitar logo: uma instrução parada no despacho seguraria os
    // outros warps do escalonador, e um KR.FRAG sem fragmentos seria repetido à toa.
    always_comb begin
        hold_fds  = !fu_ready[FU_FDS];
        hold_tex  = !tex_req_ready;
        hold_frag = !frag_avail || (sf_st == SF_FRAG);
        for (int s = 0; s < 2; s++) if (disp_valid[s]) begin
            if (disp[s].d.fu == FU_FDS) hold_fds = 1'b1;
            if (disp[s].d.fu == FU_TEX) hold_tex = 1'b1;
            if (disp[s].d.fu == FU_SFU && disp[s].d.op == SFU_FRAG) hold_frag = 1'b1;
        end
    end
    always_comb begin
        for (int w = 0; w < NW; w++) begin
            logic h;
            case (ib[w][ib_hd[w]].d.fu)
                FU_LSU:  h = lsu_wbusy[w] || (disp_valid[w % 2] && disp[w % 2].d.fu == FU_LSU && disp[w % 2].w == WID_W'(w));
                FU_FDS:  h = hold_fds;
                FU_TEX:  h = hold_tex;
                // com threads ainda por chegar, o KR.FRAG precisa ser emitido para estacionar o grupo
                FU_SFU:
                    if (ib[w][ib_hd[w]].d.op == SFU_FRAG)
                        h = hold_frag && (w_park[w] == 0) && (ib[w][ib_hd[w]].mask == w_alive[w]);
                    else    // KR.ROP: o fragmento anterior destas lanes já saiu do registro de espera
                        h = (ib[w][ib_hd[w]].d.op == SFU_ROP) && (rop_pend[w] & ib[w][ib_hd[w]].mask) != 0;
                default: h = 1'b0;
            endcase
            iss_req[w] = (ib_n[w] != 0) && !hazard(ib[w][ib_hd[w]].d, w_sb[w]) && !h &&
                         !(needs_drain(ib[w][ib_hd[w]].d) && w_infl[w] != 0);
        end
        for (int s = 0; s < 2; s++) begin
            iss_ok[s] = 1'b0; iw[s] = WID_W'(s);
            for (int i = 1; i <= NW / 2; i++) begin
                int k;
                k = ((int'(iss_last[s]) / 2 + i) % (NW / 2)) * 2 + s;
                if (!iss_ok[s] && iss_req[k]) begin iss_ok[s] = 1'b1; iw[s] = WID_W'(k); end
            end
            ih[s] = ib[iw[s]][ib_hd[iw[s]]];
            iss_fire[s] = iss_ok[s] && (!disp_valid[s] || disp_go[s]);
        end
        // unidade -> escalonador
        for (int f = 0; f < NUM_FU; f++) begin
            logic [1:0] want;
            for (int s = 0; s < 2; s++) want[s] = disp_valid[s] && (disp[s].d.fu == fu_t'(f));
            fu_sel[f] = (&want) ? disp_pri : want[1];
            fu_go[f]  = (|want) && fu_ready[f];
            fu_gnt[f] = {want[1] && fu_sel[f], want[0] && !fu_sel[f]};
        end
        for (int s = 0; s < 2; s++)
            disp_go[s] = disp_valid[s] && fu_go[disp[s].d.fu] && fu_sel[disp[s].d.fu] == s[0];
    end

    // Banco de registradores: um banco por escalonador (warps pares/ímpares), uma
    // coluna por lane: {warp/2, reg 0..63 (x0..x31, f0..f31)}
    logic [NT-1:0][31:0] rf_a [2], rf_b [2], rf_c [2];
    logic [1:0]          wb_fire;
    wb_t                 wbr [2];
    for (genvar s = 0; s < 2; s++) begin : g_rf
        for (genvar l = 0; l < NT; l++) begin : g_l
            krypton_rf_3r1w #(.DEPTH(NW / 2 * 64), .W(32)) u_rf (
                .clk(clk),
                // só lê os operandos que a instrução usa, nas lanes ativas
                .re({3{iss_ok[s] && ih[s].mask[l]}} & {ih[s].d.use_rs3, ih[s].d.use_rs2, ih[s].d.use_rs1}),
                .we(wb_fire[s] && wbr[s].wb && wbr[s].mask[l]),
                .wa({wbr[s].w[WID_W-1:1], wbr[s].rd}), .wd(wbr[s].data[l]),
                .ra0({iw[s][WID_W-1:1], ih[s].d.rs1}), .rd0(rf_a[s][l]),
                .ra1({iw[s][WID_W-1:1], ih[s].d.rs2}), .rd1(rf_b[s][l]),
                .ra2({iw[s][WID_W-1:1], ih[s].d.rs3}), .rd2(rf_c[s][l])
            );
        end
    end

    // =====================================================================
    // WRITEBACK: um árbitro round-robin por banco de registradores
    // =====================================================================
    logic [NUM_FU-1:0] wb_v, wb_g;
    wb_t               wb_s [NUM_FU];
    logic [2:0]        wb_last [2];
    always_comb begin
        wb_g = '0;
        for (int s = 0; s < 2; s++) begin
            logic [NUM_FU-1:0] rq, hi, g;
            for (int k = 0; k < NUM_FU; k++) begin
                rq[k] = wb_v[k] && wb_s[k].w[0] == s[0];
                hi[k] = rq[k] && 3'(k) > wb_last[s];
            end
            g = (hi != '0) ? hi & (~hi + 1'b1) : rq & (~rq + 1'b1);
            wb_fire[s] = |rq;
            wb_g = wb_g | g;
            wbr[s] = '0;                                    // seleção AND-OR: um nível para o dado largo
            for (int k = 0; k < NUM_FU; k++) wbr[s] = wbr[s] | (wb_s[k] & {$bits(wb_t){g[k]}});
        end
    end

    // =====================================================================
    // Unidades funcionais
    // =====================================================================
    wire go_alu = fu_go[FU_ALU];
    wire go_mul = fu_go[FU_MUL];
    wire go_div = fu_go[FU_DIV];
    wire go_fpu = fu_go[FU_FPU];
    wire go_fds = fu_go[FU_FDS];
    wire go_lsu = fu_go[FU_LSU];
    wire go_sfu = fu_go[FU_SFU];
    // operandos de cada unidade
    ex_t xa, xm, xd, xf, xq, xl, xs, xt;
    // isolamento: a unidade que não foi pedida vê operandos zerados e não chaveia
    function automatic ex_t opnd(input logic [1:0] g, input ex_t d0, input ex_t d1);
        return ({$bits(ex_t){g[0]}} & d0) | ({$bits(ex_t){g[1]}} & d1);
    endfunction
    assign xa = opnd(fu_gnt[FU_ALU], disp[0], disp[1]);
    assign xm = opnd(fu_gnt[FU_MUL], disp[0], disp[1]);
    assign xd = opnd(fu_gnt[FU_DIV], disp[0], disp[1]);
    assign xf = opnd(fu_gnt[FU_FPU], disp[0], disp[1]);
    assign xq = opnd(fu_gnt[FU_FDS], disp[0], disp[1]);
    assign xl = opnd(fu_gnt[FU_LSU], disp[0], disp[1]);
    assign xs = opnd(fu_gnt[FU_SFU], disp[0], disp[1]);
    assign xt = opnd(fu_gnt[FU_TEX], disp[0], disp[1]);

    // ---------------- ALU (1 ciclo) + resolução de desvios ----------------
    logic                alu_v;
    wb_t                 alu_o;
    logic                alu_res;
    logic [NT-1:0][31:0] alu_r, alu_jalr;
    logic [NT-1:0]       alu_tk;
    wire  [31:0]         alu_tgt = xa.pc + xa.d.imm, alu_pc4 = xa.pc + 32'd4;
    wb_t                 alu_n;

    always_comb begin
        alu_n.w = xa.w; alu_n.mask = xa.mask; alu_n.rd = xa.d.rd; alu_n.wb = xa.d.wb; alu_n.data = alu_r;
        alu_res = go_alu && xa.d.ctrl;
    end
    assign fu_ready[FU_ALU] = !alu_v || wb_g[FU_ALU];

    // ---------------- MUL (2 estágios: produtos parciais, soma) ----------------
    logic  mul_s1v, mul_v;
    wb_t   mul_s1, mul_o, mul_n;
    logic [4:0]                   mul_op1;
    logic [NT-1:0][31:0]          mul_r;
    always_comb begin mul_n = mul_s1; mul_n.data = mul_r; end
    wire mul_adv = !mul_v || wb_g[FU_MUL];
    assign fu_ready[FU_MUL] = !mul_s1v || mul_adv;

    // ---------------- DIV/REM (iterativo, 32 ciclos) ----------------
    logic                div_busy, div_v;
    wb_t                 div_o;
    logic [5:0]          div_cnt;
    logic [4:0]          div_op;
    logic [NT-1:0][31:0] div_r;
    wb_t                 div_out;
    assign fu_ready[FU_DIV] = !div_busy && !div_v;
    always_comb begin div_out = div_o; div_out.data = div_r; end

    // ---------------- lanes inteiras: ALU, MUL e DIV ----------------
    for (genvar l = 0; l < NT; l++) begin : g_int
        krypton_int_lane u_int (
            .clk(clk),
            .alu_op(xa.d.op), .alu_a(xa.a[l]), .alu_b(xa.b[l]), .alu_imm(xa.d.imm), .alu_tgt(alu_tgt), .alu_pc4(alu_pc4),
            .alu_use_imm(xa.d.use_imm), .alu_r(alu_r[l]), .alu_tk(alu_tk[l]), .alu_jalr(alu_jalr[l]),
            .mul_start(go_mul && xm.mask[l]), .mul_op(xm.d.op), .mul_a(xm.a[l]), .mul_b(xm.b[l]), .mul_op1(mul_op1), .mul_r(mul_r[l]),
            .div_start(go_div && xd.mask[l]), .div_step(div_busy && div_o.mask[l]),
            .div_signed(xd.d.op == MD_DIV || xd.d.op == MD_REM), .div_rem(div_op == MD_REM || div_op == MD_REMU),
            .div_a(xd.a[l]), .div_b(xd.b[l]), .div_r(div_r[l])
        );
    end

    // ---------------- FPU (5 estágios) ----------------
    localparam int FLAT = 5;
    logic [FLAT-1:0]     fpu_pv;
    logic [WID_W-1:0]    fpu_pw [FLAT];
    logic [NT-1:0]       fpu_pm [FLAT];
    logic [5:0]          fpu_pd [FLAT];
    logic [FLAT-1:0]     fpu_pb;
    logic [NT-1:0][31:0] fpu_res;
    logic [NT-1:0][4:0]  fpu_flg;
    wire                 fpu_v   = fpu_pv[FLAT-1];
    wire                 fpu_adv = !fpu_v || wb_g[FU_FPU];
    assign fu_ready[FU_FPU] = fpu_adv;
    for (genvar l = 0; l < NT; l++) begin : g_fpu
        krypton_fpu_lane u_lane (
            .clk(clk), .rst_n(rst_n), .adv(fpu_adv), .in_valid(go_fpu && xf.mask[l]),
            .op(xf.d.op), .rm(xf.rm), .a(xf.a[l]), .b(xf.d.use_imm ? xf.d.imm : xf.b[l]), .c(xf.c[l]),
            .res(fpu_res[l]), .flags(fpu_flg[l])
        );
    end

    // ---------------- FDIV/FSQRT ----------------
    logic                fds_busy, fds_done, fds_v, fds_pend;
    logic [NT-1:0][31:0] fds_res;
    wb_t                 fds_o;
    logic [NT-1:0][4:0]  fds_fl, fds_flg;
    krypton_fdivsqrt #(.NT(NT)) u_fds (
        .clk(clk), .rst_n(rst_n), .start(go_fds), .is_sqrt(xq.d.op == FP_SQRT), .rm(xq.rm),
        .a(xq.a), .b(xq.b), .busy(fds_busy), .done(fds_done), .result(fds_res), .flags(fds_fl)
    );
    assign fu_ready[FU_FDS] = !fds_busy && !fds_v && !fds_pend;

    // ---------------- LSU ----------------
    logic                lsu_ov, lsu_busy;
    logic [WID_W-1:0]    lsu_ow;
    logic [NT-1:0]       lsu_omask;
    logic [5:0]          lsu_ord;
    logic                lsu_owb;
    logic [NT-1:0][31:0] lsu_odata;
    logic                lsu_rdy;
    logic [31:0]         dc_hits, dc_misses;

    krypton_lsu #(.NT(NT), .NW(NW), .SMEM_KB(SMEM_KB), .SIZE_KB(DCACHE_KB), .CORE_ID(CORE_ID)) u_lsu (
        .clk(clk), .rst_n(rst_n),
        .cfg_local_base(cfg_local_base), .cfg_stack_log2(cfg_stack_log2),
        .in_valid(go_lsu), .in_ready(lsu_rdy),
        .in_w(xl.w), .in_mask(xl.mask), .in_op(xl.d.op), .in_amo(xl.d.amo_op),
        .in_rd(xl.d.rd), .in_wb(xl.d.wb), .in_base(xl.a), .in_imm(xl.d.imm), .in_wdata(xl.b),
        .out_valid(lsu_ov), .out_ready(wb_g[FU_LSU]), .out_w(lsu_ow), .out_mask(lsu_omask),
        .out_rd(lsu_ord), .out_wb(lsu_owb), .out_data(lsu_odata),
        .inval_req(inval_req), .inval_done(inv_dc_done),
        .mreq_valid(dc_mreq_valid), .mreq_ready(dc_mreq_ready), .mreq(dc_mreq),
        .mrsp_valid(dc_mrsp_valid), .mrsp(dc_mrsp),
        .busy(lsu_busy), .warp_busy(lsu_wbusy), .perf_hits(dc_hits), .perf_misses(dc_misses)
    );
    assign fu_ready[FU_LSU] = lsu_rdy;

    // ---------------- SFU (CSR, EXIT, BAR, BALLOT, FRAG, ROP) ----------------
    logic                sfu_v;
    wb_t                 sfu_o;
    ex_t                 sf_x;          // instrução em espera (FRAG/ROP)
    logic                sfu_res, sfu_exit;
    logic [WID_W-1:0]    sfu_rw;
    logic [NT-1:0]       sfu_rmask;
    logic [31:0]         sfu_rpc;
    logic [NW-1:0]       bar_rel;
    logic                sync_park;     // KR.FRAG/KR.BAR com grupo parcial: estaciona
    logic [NT-1:0]       sync_m;        // máscara efetiva (grupo + estacionadas no mesmo PC)
    logic                fr_res;        // KR.FRAG concluído
    logic                fr_retry;      // KR.FRAG sem fragmentos: cancela e refaz depois (libera a SFU)
    assign fu_ready[FU_SFU] = (sf_st == SF_IDLE) && !sfu_v;

    logic [31:0] csr_s;          // valor comum às lanes (base, no caso dos ids por lane)
    logic        csr_per_lane;   // soma o número da lane
    always_comb begin
        logic [WID_W-1:0] w;
        w = xs.w; csr_s = 32'd0; csr_per_lane = 1'b0;
        case (xs.d.csr)
            CSR_FRM:      csr_s = {29'b0, w_frm[w]};
            CSR_FCSR:     csr_s = {24'b0, w_frm[w], 5'b0};
            CSR_CYCLE:    csr_s = cyc[31:0];
            CSR_CYCLEH:   csr_s = cyc[63:32];
            CSR_INSTRET:  csr_s = instret[31:0];
            CSR_INSTRETH: csr_s = instret[63:32];
            CSR_TID:      csr_per_lane = 1'b1;
            CSR_WID:      csr_s = 32'(w);
            CSR_CID:      csr_s = 32'(CORE_ID);
            CSR_NT:       csr_s = 32'(NT);
            CSR_NW:       csr_s = 32'(NW);
            CSR_NC:       csr_s = 32'(NC);
            CSR_GTID:     begin csr_s = w_gbase[w]; csr_per_lane = 1'b1; end
            CSR_ARGS:     csr_s = w_args[w];
            CSR_GROUP:    csr_s = w_group[w];
            CSR_LTID:     begin csr_s = w_lbase[w]; csr_per_lane = 1'b1; end
            CSR_GSIZE:    csr_s = w_gsize[w];
            CSR_SMEM:     csr_s = SMEM_BASE + 32'(w_bar_id[w]) * 32'(SMEM_SLC);
            CSR_STACK:    csr_s = LOCAL_BASE + (32'd1 << cfg_stack_log2);
            CSR_NGROUPS:  csr_s = w_ngroups[w];
            default:      ;
        endcase
    end
    function automatic logic [31:0] csr_read(input logic [11:0] c, input int l, input logic [4:0] ff);
        case (c)
            CSR_FFLAGS:   return {27'b0, ff};
            CSR_FCSR:     return csr_s | {27'b0, ff};
            CSR_FRAG_L1:  return fr_l1[l];
            CSR_FRAG_L2:  return fr_l2[l];
            CSR_FRAG_Z:   return fr_z[l];
            CSR_FRAG_TRI: return fr_tri[l];
            default:      return csr_s + (csr_per_lane ? 32'(l) : 32'd0);
        endcase
    endfunction

    // primeira lane ativa (valor escalar para escrita de CSR)
    function automatic int first_lane(input logic [NT-1:0] m);
        for (int l = 0; l < NT; l++) if (m[l]) return l;
        return 0;
    endfunction

    assign frag_req_valid = (sf_st == SF_FRAG);
    assign fr_res         = (sf_st == SF_FRAG) && frag_req_ready;
    assign fr_retry       = (sf_st == SF_FRAG) && !frag_req_ready;
    assign frag_req_mask  = sf_x.mask;
    assign rop_valid      = (sf_st == SF_ROP);
    assign rop_mask       = sf_x.mask;
    assign rop_w          = sf_x.w;
    assign frag_req_w     = sf_x.w;
    assign rop_pos        = sf_x.a;
    assign rop_color      = sf_x.b;
    // KR.ROP sem profundidade explícita usa o z interpolado do fragmento (late-Z/discard)
    assign rop_depth      = sf_x.d.imm[0] ? sf_x.c : fr_zr;
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32)) u_fr_l1 (.clk(clk), .we({NT{fr_res}}), .wa(sf_x.w), .wd(frag_l1), .ra(xs.w), .rd(fr_l1));
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32)) u_fr_l2 (.clk(clk), .we({NT{fr_res}}), .wa(sf_x.w), .wd(frag_l2), .ra(xs.w), .rd(fr_l2));
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32)) u_fr_tr (.clk(clk), .we({NT{fr_res}}), .wa(sf_x.w), .wd(frag_tri), .ra(xs.w), .rd(fr_tri));
    krypton_rf_1w #(.DEPTH(NW), .W(NT * 32), .NR(2)) u_fr_z (.clk(clk), .we({NT{fr_res}}), .wa(sf_x.w), .wd(frag_z),
        .ra({sf_x.w, xs.w}), .rd({fr_zr, fr_z}));

    // resolução de controle pela SFU (combinacional no despacho)
    logic             bar_hit;
    logic [WID_W:0]   bar_n;
    always_comb begin
        logic [NT-1:0] others, same;
        sfu_res  = 1'b0;
        sfu_exit = 1'b0;
        sfu_rw   = xs.w;
        sfu_rmask = xs.mask;
        sfu_rpc  = xs.pc;
        bar_rel  = '0;
        bar_hit  = 1'b0;
        bar_n    = bar_arr[w_bar_id[xs.w]] + 1;
        // ponto de reconvergência: há threads vivas, não estacionadas, fora deste grupo?
        others = w_alive[xs.w] & ~w_park[xs.w] & ~xs.mask;
        for (int l = 0; l < NT; l++) same[l] = w_park[xs.w][l] && (w_tpc[xs.w][l] == xs.pc);
        sync_m    = xs.mask | same;
        sync_park = go_sfu && (xs.d.op == SFU_FRAG || xs.d.op == SFU_BAR) && (others != 0);
        if (go_sfu && !sync_park) begin
            case (xs.d.op)
                SFU_EXIT: begin sfu_res = 1'b1; sfu_exit = 1'b1; end
                SFU_BAR: begin
                    sfu_rmask = sync_m;
                    if (bar_n == w_bar_cnt[xs.w]) begin
                        bar_hit = 1'b1;
                        sfu_res = 1'b1;
                        for (int w = 0; w < NW; w++)
                            if (w_barw[w] && w_bar_id[w] == w_bar_id[xs.w]) bar_rel[w] = 1'b1;
                    end
                end
                SFU_CSRRW, SFU_CSRRS, SFU_CSRRC: sfu_res = xs.d.ctrl;   // leitura pura já avançou no decode
                default: ;
            endcase
        end
    end

    // ---------------- TEX ----------------
    assign tex_req_valid = |{disp_valid[0] && disp[0].d.fu == FU_TEX, disp_valid[1] && disp[1].d.fu == FU_TEX};
    assign tex_req_w     = xt.w;
    assign tex_req_rd    = xt.d.rd;
    assign tex_req_mask  = xt.mask;
    assign tex_req_op    = xt.d.op;
    assign tex_req_u     = xt.a;
    assign tex_req_v     = xt.b;
    assign tex_req_desc  = xt.c;
    assign fu_ready[FU_TEX] = tex_req_ready;
    assign tex_rsp_ready = wb_g[FU_TEX];

    // fontes de writeback
    always_comb begin
        wb_v[FU_ALU] = alu_v;  wb_s[FU_ALU] = alu_o;
        wb_v[FU_MUL] = mul_v;  wb_s[FU_MUL] = mul_o;
        wb_v[FU_DIV] = div_v;  wb_s[FU_DIV] = div_out;
        wb_v[FU_FPU] = fpu_v;
        wb_s[FU_FPU] = '{w: fpu_pw[FLAT-1], mask: fpu_pm[FLAT-1], rd: fpu_pd[FLAT-1], wb: fpu_pb[FLAT-1], data: fpu_res};
        wb_v[FU_FDS] = fds_v;  wb_s[FU_FDS] = fds_o;
        wb_v[FU_LSU] = lsu_ov;
        wb_s[FU_LSU] = '{w: lsu_ow, mask: lsu_omask, rd: lsu_ord, wb: lsu_owb, data: lsu_odata};
        wb_v[FU_SFU] = sfu_v;  wb_s[FU_SFU] = sfu_o;
        wb_v[FU_TEX] = tex_rsp_valid;
        wb_s[FU_TEX] = '{w: tex_rsp_w, mask: tex_rsp_mask, rd: tex_rsp_rd, wb: (tex_rsp_rd != 0), data: tex_rsp_data};
    end

    // =====================================================================
    // Atualização do PC das threads (min-PC)
    // =====================================================================
    // Caso comum: todas as threads vivas juntas (w_conv). Só w_pc avança, no mesmo ciclo do evento;
    // os PCs por thread (w_tpc) não são escritos. Quando o warp diverge, w_tpc é atualizado e uma
    // unidade compartilhada (árvore de comparadores, um warp por ciclo) acha o menor PC em 2 ciclos.
    logic [NW-1:0]        w_conv, w_slow;
    logic                 mp_v;
    logic [WID_W-1:0]     mp_w, mp_pick;
    logic [NT-1:0][31:0]  mp_t;
    logic [NT-1:0]        mp_cand, mp_mm;
    logic [31:0]          mp_pc;
    always_comb begin
        mp_pick = '0;
        for (int w = NW - 1; w >= 0; w--) if (w_slow[w]) mp_pick = WID_W'(w);
    end
    always_comb begin
        logic [NT-1:0][31:0]   t;
        logic [NT-1:0]         v;
        logic [NT-1:0][NT-1:0] m;
        t = mp_t; v = mp_cand; m = '0;
        for (int l = 0; l < NT; l++) m[l][l] = mp_cand[l];
        for (int n = NT / 2; n >= 1; n = n / 2)
            for (int i = 0; i < n; i++) begin
                logic lt, eq, ta;
                lt = t[2*i] < t[2*i+1]; eq = (t[2*i] == t[2*i+1]);
                ta = v[2*i] && (!v[2*i+1] || lt);
                m[i] = (v[2*i] && v[2*i+1] && eq) ? (m[2*i] | m[2*i+1]) : ta ? m[2*i] : m[2*i+1];
                t[i] = ta ? t[2*i] : t[2*i+1];
                v[i] = v[2*i] | v[2*i+1];
            end
        mp_pc = t[0]; mp_mm = m[0];
    end

    // Eventos de controle registrados: o warp está travado, e o PC muda no ciclo seguinte à resolução
    logic                 br_v, br_jal, br_jalr, se_v, se_ex, wfrm_v;
    logic [WID_W-1:0]     br_w, se_w, wfrm_w;
    logic [NT-1:0]        br_m, br_tk, se_m, se_set;
    logic [31:0]          br_tgt, br_pc4, se_pc;
    logic [NT-1:0][31:0]  br_ja;
    logic [NW-1:0]        se_rel;
    logic [2:0]           wfrm;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin br_v <= 1'b0; se_v <= 1'b0; se_rel <= '0; end
        else begin
            br_v <= alu_res; se_rel <= bar_rel;
            se_v <= sfu_res || sync_park || fr_res || fr_retry;
        end
    end
    always_ff @(posedge clk) begin
        if (alu_res) begin
            br_w <= xa.w; br_m <= xa.mask; br_tk <= alu_tk & xa.mask; br_tgt <= alu_tgt; br_pc4 <= alu_pc4;
            br_jal <= (xa.d.op == ALU_JAL); br_jalr <= (xa.d.op == ALU_JALR);
            if (xa.d.op == ALU_JALR) br_ja <= alu_jalr;
        end
        if (go_sfu) begin                                   // resolução ou estacionamento (PCs não mudam)
            se_w <= xs.w; se_m <= sync_park ? '0 : sfu_rmask; se_set <= sync_park ? xs.mask : '0;
            se_ex <= sfu_exit; se_pc <= sfu_rpc + 4;
        end else if (sf_st == SF_FRAG) begin                // sem fragmentos: refaz o KR.FRAG
            se_w <= sf_x.w; se_m <= fr_res ? sf_x.mask : '0; se_set <= '0; se_ex <= 1'b0; se_pc <= sf_x.pc + 4;
        end
    end

    // =====================================================================
    // Estado sequencial
    // =====================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_active <= '0; w_lock <= '0; w_barw <= '0; w_conv <= '0; w_slow <= '0; mp_v <= 1'b0;
            for (int w = 0; w < NW; w++) begin
                w_infl[w] <= '0; w_ibc[w] <= '0; ib_n[w] <= '0; ib_hd[w] <= '0;
                w_sb[w] <= '0; bar_arr[w] <= '0; w_alive[w] <= '0; w_park[w] <= '0;
            end
            sch_last <= '0; iss_last[0] <= '0; iss_last[1] <= WID_W'(1); wb_last[0] <= '0; wb_last[1] <= '0;
            disp_valid <= '0; disp_pri <= 1'b0;
            alu_v <= 1'b0; mul_s1v <= 1'b0; mul_v <= 1'b0; div_busy <= 1'b0; div_v <= 1'b0;
            fpu_pv <= '0; fds_v <= 1'b0; fds_pend <= 1'b0;
            sf_st <= SF_IDLE; sfu_v <= 1'b0;
            err_valid <= 1'b0;
            cyc <= '0; instret <= '0; iss_cnt <= '0;
            perf_instrs <= '0; perf_active_cycles <= '0;
            inv_ic_done <= 1'b0; wfrm_v <= 1'b0;
        end else begin
            cyc <= cyc + 1;
            if (w_active != 0) perf_active_cycles <= perf_active_cycles + 1;
            if (err_clear) err_valid <= 1'b0;
            wfrm_v <= 1'b0;
            if (wfrm_v) w_frm[wfrm_w] <= wfrm;

            // invalidação das L1
            if (!inval_req) begin
                inv_ic_done <= 1'b0;
            end else begin
                if (!ic_req_valid && ic_req_ready) inv_ic_done <= 1'b1;
            end

            // ---------------- SCHED ----------------
            if (sch_fire) begin
                sch_last   <= sw;
                w_lock[sw] <= 1'b1;
            end

            // ---------------- ISSUE ----------------
            if (fu_go != 0) disp_pri <= !disp_pri;
            iss_cnt     <= 2'(iss_fire[0]) + 2'(iss_fire[1]);
            instret     <= instret + 64'(iss_cnt);
            perf_instrs <= perf_instrs + 32'(iss_cnt);
            for (int s = 0; s < 2; s++) begin
                if (iss_fire[s]) begin
                    iss_last[s]   <= iw[s];
                    disp_valid[s] <= 1'b1;
                    disp[s].w     <= iw[s];
                    disp[s].mask  <= ih[s].mask;
                    disp[s].pc    <= ih[s].pc;
                    disp[s].instr <= ih[s].instr;
                    disp[s].d     <= ih[s].d;
                    disp[s].rm    <= (ih[s].d.rm == 3'd7) ? w_frm[iw[s]] : ih[s].d.rm;
                    // só os operandos usados das lanes ativas são lidos (os demais não chaveiam)
                    for (int l = 0; l < NT; l++) if (ih[s].mask[l]) begin
                        if (ih[s].d.csr_imm)      disp[s].a[l] <= ih[s].d.imm;
                        else if (ih[s].d.use_rs1) disp[s].a[l] <= (ih[s].d.rs1 == 6'd0) ? 32'd0 : rf_a[s][l];
                        if (ih[s].d.use_rs2)      disp[s].b[l] <= (ih[s].d.rs2 == 6'd0) ? 32'd0 : rf_b[s][l];
                        if (ih[s].d.use_rs3)      disp[s].c[l] <= (ih[s].d.rs3 == 6'd0) ? 32'd0 : rf_c[s][l];
                    end
                end else if (disp_go[s]) disp_valid[s] <= 1'b0;
            end

            // ---------------- WRITEBACK ----------------
            for (int s = 0; s < 2; s++)
                if (wb_fire[s])
                    for (int k = 0; k < NUM_FU; k++)
                        if (wb_g[k] && wb_s[k].w[0] == s[0]) wb_last[s] <= 3'(k);

            // ---------------- ALU ----------------
            if (go_alu) begin
                alu_v <= 1'b1; alu_o <= alu_n;
            end else if (wb_g[FU_ALU]) alu_v <= 1'b0;

            // ---------------- MUL ----------------
            if (mul_adv) begin
                mul_v <= mul_s1v;
                if (mul_s1v) mul_o <= mul_n;
            end
            if (go_mul) begin
                mul_s1v <= 1'b1; mul_op1 <= xm.d.op;
                mul_s1.w <= xm.w; mul_s1.mask <= xm.mask; mul_s1.rd <= xm.d.rd; mul_s1.wb <= xm.d.wb;
            end else if (mul_adv) mul_s1v <= 1'b0;

            // ---------------- DIV ----------------
            if (go_div) begin
                div_busy <= 1'b1;
                div_cnt  <= 6'd32;
                div_op   <= xd.d.op;
                div_o.w <= xd.w; div_o.mask <= xd.mask; div_o.rd <= xd.d.rd; div_o.wb <= xd.d.wb;
            end else if (div_busy) begin
                div_cnt <= div_cnt - 1;
                if (div_cnt == 1) begin
                    div_busy <= 1'b0;
                    div_v    <= 1'b1;
                end
            end
            if (div_v && !div_busy && wb_g[FU_DIV]) div_v <= 1'b0;

            // ---------------- FPU ----------------
            if (fpu_adv) begin
                fpu_pv <= {fpu_pv[FLAT-2:0], go_fpu};
                fpu_pb <= {fpu_pb[FLAT-2:0], xf.d.wb};
                for (int i = 1; i < FLAT; i++) begin
                    fpu_pw[i] <= fpu_pw[i-1]; fpu_pm[i] <= fpu_pm[i-1]; fpu_pd[i] <= fpu_pd[i-1];
                end
                fpu_pw[0] <= xf.w; fpu_pm[0] <= xf.mask; fpu_pd[0] <= xf.d.rd;
            end
            // fflags: acumula por thread no writeback
            if (fpu_v && wb_g[FU_FPU])
                for (int l = 0; l < NT; l++)
                    if (fpu_pm[FLAT-1][l]) w_fflags[fpu_pw[FLAT-1]][l] <= w_fflags[fpu_pw[FLAT-1]][l] | fpu_flg[l];
            if (fds_v && wb_g[FU_FDS] && !(fpu_v && wb_g[FU_FPU] && fpu_pw[FLAT-1] == fds_o.w))
                for (int l = 0; l < NT; l++)
                    if (fds_o.mask[l]) w_fflags[fds_o.w][l] <= w_fflags[fds_o.w][l] | fds_flg[l];

            // ---------------- FDIV/FSQRT ----------------
            if (go_fds) begin
                fds_pend <= 1'b1;
                fds_o.w <= xq.w; fds_o.mask <= xq.mask; fds_o.rd <= xq.d.rd; fds_o.wb <= xq.d.wb;
            end
            if (fds_done) begin
                fds_pend <= 1'b0;
                fds_v    <= 1'b1;
                fds_o.data <= fds_res; fds_flg <= fds_fl;
            end else if (wb_g[FU_FDS]) fds_v <= 1'b0;

            // ---------------- SFU ----------------
            if (wb_g[FU_SFU]) sfu_v <= 1'b0;
            if (go_sfu && sync_park) begin
                // grupo estacionado: completa sem efeito (máscara vazia libera o scoreboard)
                sfu_o.w <= xs.w; sfu_o.mask <= '0; sfu_o.rd <= xs.d.rd; sfu_o.wb <= xs.d.wb;
                sfu_v <= 1'b1;
            end else if (go_sfu) begin
                sfu_o.w <= xs.w; sfu_o.mask <= xs.mask; sfu_o.rd <= xs.d.rd; sfu_o.wb <= xs.d.wb;
                case (xs.d.op)
                    SFU_CSRRW, SFU_CSRRS, SFU_CSRRC: begin
                        int fl;
                        fl = first_lane(xs.mask);
                        for (int l = 0; l < NT; l++) begin
                            logic [31:0] old, src, nv;
                            old = csr_read(xs.d.csr, l, w_fflags[xs.w][l]);
                            src = xs.a[l];
                            nv  = (xs.d.op == SFU_CSRRW) ? src :
                                  (xs.d.op == SFU_CSRRS) ? (old | src) : (old & ~src);
                            sfu_o.data[l] <= old;
                            // fflags é por thread; frm é do warp (vale o da primeira lane ativa)
                            if (xs.mask[l] && !(xs.d.op != SFU_CSRRW && xs.d.use_rs1 && xs.d.rs1 == 0) &&
                                !(xs.d.op != SFU_CSRRW && xs.d.csr_imm && xs.d.imm == 0)) begin
                                if (xs.d.csr == CSR_FFLAGS || xs.d.csr == CSR_FCSR) w_fflags[xs.w][l] <= nv[4:0];
                                if (l == fl && (xs.d.csr == CSR_FRM || xs.d.csr == CSR_FCSR)) begin
                                    wfrm_v <= 1'b1; wfrm_w <= xs.w; wfrm <= (xs.d.csr == CSR_FRM) ? nv[2:0] : nv[7:5];
                                end
                            end
                        end
                        sfu_v <= 1'b1;
                    end
                    SFU_EXIT: begin
                        if (xs.d.illegal && !err_valid) begin
                            err_valid <= 1'b1;
                            err_pc    <= xs.pc;
                            err_instr <= xs.instr;
                            err_w     <= xs.w;
                        end
                        sfu_v <= 1'b1;
                    end
                    SFU_BAR: begin
                        if (bar_hit) bar_arr[w_bar_id[xs.w]] <= '0;
                        else begin
                            bar_arr[w_bar_id[xs.w]] <= bar_n;
                            w_barw[xs.w] <= 1'b1;
                            w_barm[xs.w] <= sync_m;
                        end
                        sfu_o.mask <= sync_m;
                        sfu_v <= 1'b1;
                    end
                    SFU_BALLOT: begin
                        logic [31:0] bm;
                        bm = '0;
                        for (int l = 0; l < NT; l++) if (xs.mask[l] && xs.a[l] != 0) bm[l] = 1'b1;
                        for (int l = 0; l < NT; l++) sfu_o.data[l] <= bm;
                        sfu_v <= 1'b1;
                    end
                    SFU_FRAG: begin
                        sf_st <= SF_FRAG; sf_x <= xs; sf_x.mask <= sync_m;
                        sfu_o.mask <= sync_m;
                    end
                    SFU_ROP:  begin sf_st <= SF_ROP;  sf_x <= xs; end
                    default:  sfu_v <= 1'b1;
                endcase
            end
            if (fr_res) begin
                for (int l = 0; l < NT; l++) begin
                    sfu_o.data[l] <= frag_pos[l];
                end
                sfu_v <= 1'b1;
                sf_st <= SF_IDLE;
            end
            if (fr_retry) begin
                // nada a entregar agora: não ocupa a SFU (os KR.ROP de outros warps
                // liberam os pixels que o rasterizador espera); o warp repete o KR.FRAG
                sfu_o.mask <= '0;
                sfu_v <= 1'b1;
                sf_st <= SF_IDLE;
            end
            if (sf_st == SF_ROP) begin
                sfu_v <= 1'b1;
                sf_st <= SF_IDLE;
            end

            // ---------------- menor PC dos warps divergentes ----------------
            mp_v <= (w_slow != '0);
            if (w_slow != '0) begin
                mp_w <= mp_pick; mp_t <= w_tpc[mp_pick]; w_slow[mp_pick] <= 1'b0;
                // threads executáveis; se todas estiverem estacionadas, o grupo estacionado de menor PC
                mp_cand <= ((w_alive[mp_pick] & ~w_park[mp_pick]) != '0) ? (w_alive[mp_pick] & ~w_park[mp_pick]) : w_alive[mp_pick];
            end
            if (mp_v) begin
                w_pc[mp_w] <= mp_pc; w_gmask[mp_w] <= mp_mm; w_lock[mp_w] <= 1'b0;
                w_conv[mp_w] <= (mp_mm == w_alive[mp_w]) && (w_park[mp_w] == '0);
            end

            // ---------------- Estado dos warps ----------------
            for (int w = 0; w < NW; w++) begin
                logic                ev, ex;
                logic [NT-1:0]       m, alive, setp, clrp, park;
                logic                uni, vec;              // PC novo igual em todo o grupo / vem da ALU
                logic [31:0]         npc;
                ev = 1'b0; ex = 1'b0; m = '0; npc = fpc + (fpair ? 32'd8 : 32'd4); setp = '0; clrp = '0; uni = 1'b1; vec = 1'b0;
                if (dec_adv && fw == WID_W'(w)) begin
                    ev = 1'b1; m = fmask;
                end else if (br_v && br_w == WID_W'(w)) begin
                    ev = 1'b1; m = br_m; vec = 1'b1;
                    npc = (br_jal || br_tk != 0) ? br_tgt : br_pc4;
                    uni = !br_jalr && (br_tk == 0 || br_tk == br_m);
                end else if (se_v && se_w == WID_W'(w)) begin
                    ev = 1'b1; m = se_m; setp = se_set; ex = se_ex; clrp = se_m;
                    npc = se_pc;
                end else if (se_rel[w]) begin
                    ev = 1'b1; m = w_barm[w]; clrp = w_barm[w];
                    npc = w_pc[w] + 4;
                end
                if (ev) begin
                    alive = ex ? (w_alive[w] & ~m) : w_alive[w];
                    park  = (w_park[w] | setp) & ~clrp & alive;
                    w_park[w]  <= park;
                    w_alive[w] <= alive;
                    w_barw[w]  <= 1'b0;
                    if (w_conv[w] && m == '0) w_lock[w] <= 1'b0;        // repete o KR.FRAG no mesmo PC
                    else if (uni && (alive & ~m) == '0 && park == '0) begin
                        w_conv[w] <= 1'b1; w_pc[w] <= npc; w_gmask[w] <= alive; w_lock[w] <= 1'b0;
                    end else begin
                        w_conv[w] <= 1'b0; w_slow[w] <= (alive != '0);
                        for (int l = 0; l < NT; l++)
                            if (m[l]) w_tpc[w][l] <= !vec ? npc : br_jalr ? br_ja[l] : (br_jal || br_tk[l]) ? br_tgt : br_pc4;
                    end
                end else if (dec_hold && fw == WID_W'(w)) begin
                    w_pc[w] <= fpc + 4;
                    if (!w_conv[w]) for (int l = 0; l < NT; l++) if (fmask[l]) w_tpc[w][l] <= fpc + 4;
                end

                // buffer de instruções / contadores
                begin
                    logic       push, pop, wbk;
                    logic [2:0] npush;
                    push  = ic_rsp_valid && fw == WID_W'(w);
                    npush = push ? (fpair ? 3'd2 : 3'd1) : 3'd0;
                    pop   = iss_fire[w % 2] && iw[w % 2] == WID_W'(w);
                    wbk   = wb_fire[w % 2] && wbr[w % 2].w == WID_W'(w);
                    if (push) ib[w][2'(ib_hd[w] + ib_n[w][1:0])] <= '{mask: fmask, pc: fpc, instr: finstr[0], d: fdec[0]};
                    if (push && fpair)
                        ib[w][2'(ib_hd[w] + ib_n[w][1:0] + 2'd1)] <= '{mask: fmask, pc: fpc + 4, instr: finstr[1], d: fdec[1]};
                    if (pop) ib_hd[w] <= ib_hd[w] + 2'd1;
                    ib_n[w]  <= ib_n[w] + npush - (pop ? 3'd1 : 3'd0);
                    w_ibc[w] <= w_ibc[w] + ((sch_fire && sw == WID_W'(w)) ? 3'd2 : 3'd0)
                              - ((push && !fpair) ? 3'd1 : 3'd0) - (pop ? 3'd1 : 3'd0);
                    w_infl[w] <= w_infl[w] + (pop ? 5'd1 : 5'd0) - (wbk ? 5'd1 : 5'd0);
                    // scoreboard
                    begin
                        logic [63:0] sb;
                        sb = w_sb[w];
                        if (wbk && wbr[w % 2].wb) sb[wbr[w % 2].rd] = 1'b0;
                        if (pop && ih[w % 2].d.wb) sb[ih[w % 2].d.rd] = 1'b1;
                        w_sb[w] <= sb;
                    end
                    // fim do warp
                    if (w_active[w] && w_alive[w] == 0 && w_infl[w] == 0 && w_ibc[w] == 0 && ib_n[w] == 0)
                        w_active[w] <= 1'b0;
                end

                // lançamento
                if (launch_valid && launch_wid == WID_W'(w)) begin
                    w_active[w]  <= 1'b1;
                    w_conv[w]    <= 1'b1;
                    w_lock[w]    <= 1'b0;
                    w_barw[w]    <= 1'b0;
                    w_alive[w]   <= launch_mask;
                    w_park[w]    <= '0;
                    w_pc[w]      <= launch_pc;
                    w_gmask[w]   <= launch_mask;
                    w_frm[w]     <= 3'd0;
                    w_fflags[w]  <= '0;
                    w_args[w]    <= launch_args;
                    w_group[w]   <= launch_group;
                    w_gbase[w]   <= launch_gbase;
                    w_lbase[w]   <= launch_lbase;
                    w_gsize[w]   <= launch_gsize;
                    w_ngroups[w] <= launch_ngroups;
                    w_bar_id[w]  <= launch_bar_id;
                    w_bar_cnt[w] <= launch_bar_cnt;
                end
            end
        end
    end

`ifndef SYNTHESIS
    // perfil (+krperf): onde o núcleo gasta os ciclos
    logic [31:0] pf_issue, pf_noready, pf_dispstall, pf_fragretry, pf_frag_ok, pf_tex_busy, pf_lsu_busy, pf_fds_busy, pf_div_busy;
    logic [31:0] pf_fu_stall [NUM_FU];
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            pf_issue <= 0; pf_noready <= 0; pf_dispstall <= 0; pf_fragretry <= 0; pf_frag_ok <= 0;
            pf_tex_busy <= 0; pf_lsu_busy <= 0; pf_fds_busy <= 0; pf_div_busy <= 0;
            for (int i = 0; i < NUM_FU; i++) pf_fu_stall[i] <= 0;
        end else if (w_active != 0) begin
            pf_issue <= pf_issue + 32'(iss_fire[0]) + 32'(iss_fire[1]);
            if (iss_fire != 0) ;
            else if (iss_ok == 0) pf_noready <= pf_noready + 1;
            else pf_dispstall <= pf_dispstall + 1;
            for (int s = 0; s < 2; s++)
                if (disp_valid[s] && !disp_go[s]) pf_fu_stall[disp[s].d.fu] <= pf_fu_stall[disp[s].d.fu] + 1;
            if (fr_retry) pf_fragretry <= pf_fragretry + 1;
            if (fr_res) pf_frag_ok <= pf_frag_ok + 1;
            if (!tex_req_ready) pf_tex_busy <= pf_tex_busy + 1;
            if (lsu_busy) pf_lsu_busy <= pf_lsu_busy + 1;
            if (fds_busy) pf_fds_busy <= pf_fds_busy + 1;
            if (div_busy) pf_div_busy <= pf_div_busy + 1;
        end
    end
    final if ($test$plusargs("krperf"))
        $display("perf core%0d: dc_hit=%0d dc_miss=%0d ativo=%0d emitidas=%0d sem_pronto=%0d disp_bloq=%0d [alu %0d mul %0d div %0d fpu %0d fds %0d lsu %0d sfu %0d tex %0d] frag ok=%0d retry=%0d tex_ocupada=%0d lsu_ocupada=%0d fds_ocupada=%0d",
                 CORE_ID, dc_hits, dc_misses, perf_active_cycles, pf_issue, pf_noready, pf_dispstall, pf_fu_stall[0], pf_fu_stall[1], pf_fu_stall[2],
                 pf_fu_stall[3], pf_fu_stall[4], pf_fu_stall[5], pf_fu_stall[6], pf_fu_stall[7], pf_frag_ok, pf_fragretry,
                 pf_tex_busy, pf_lsu_busy, pf_fds_busy);

    // depuração: +krdbg imprime o estado a cada 100k ciclos
    always_ff @(posedge clk) begin
        if ($test$plusargs("krdbg") && cyc[16:0] == 0 && cyc != 0) begin
            $display("[%0d] core%0d sf_st=%0d disp_v=%0d fu=%0d lsu_busy=%0d", cyc, CORE_ID, sf_st, disp_valid, disp[0].d.fu, lsu_busy);
            for (int w = 0; w < NW; w++)
                if (w_active[w])
                    $display("   w%0d lock=%0d barw=%0d alive=%h park=%h pc=%h gmask=%h ibc=%0d ibn=%0d infl=%0d sb=%h",
                             w, w_lock[w], w_barw[w], w_alive[w], w_park[w], w_pc[w], w_gmask[w], w_ibc[w], ib_n[w], w_infl[w], w_sb[w]);
        end
    end
`endif

    assign inval_done = inv_ic_done && inv_dc_done;
    assign warp_busy = w_active;
    assign idle      = (w_active == 0) && !lsu_busy && (disp_valid == 0);
    assign perf_ic_miss = ic_misses;
    assign perf_dc_miss = dc_misses;

endmodule
