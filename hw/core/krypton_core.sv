`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_core
 * @brief Núcleo de shader Krypton: SIMT RV32IMAF + extensões Krypton.
 *
 *  Pipeline:
 *   SCHED  escolhe um warp pronto (round-robin) e busca a instrução do PC do
 *          grupo de threads ativo; o warp fica travado até a decodificação
 *          (instruções comuns) ou até a resolução (desvios, saltos, EXIT, BAR, CSR).
 *   FETCH  I$ (acerto em 1 ciclo).
 *   DECODE decodifica e enfileira no buffer de instruções do warp (2 entradas).
 *   ISSUE  escolhe um warp cuja instrução não tenha dependências no scoreboard
 *          e lê os operandos (x/f, NT lanes) do banco de registradores.
 *   DISP   entrega à unidade funcional: ALU, MUL, DIV, FPU, FDIV/FSQRT, LSU, SFU, TEX.
 *   WB     um resultado por ciclo volta ao banco de registradores.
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
    output logic                  frag_req_valid,
    output logic [NT-1:0]         frag_req_mask,
    input  wire                   frag_req_ready,
    input  wire  [NT-1:0][31:0]   frag_pos,
    input  wire  [NT-1:0][31:0]   frag_l1,
    input  wire  [NT-1:0][31:0]   frag_l2,
    input  wire  [NT-1:0][31:0]   frag_z,
    input  wire  [NT-1:0][31:0]   frag_tri,

    // ROP
    output logic                  rop_valid,
    input  wire                   rop_ready,
    output logic [NT-1:0]         rop_mask,
    output logic [NT-1:0][31:0]   rop_pos,
    output logic [NT-1:0][31:0]   rop_color,
    output logic [NT-1:0][31:0]   rop_depth,
    output logic                  rop_has_depth,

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
    logic [1:0]           w_ibc    [NW];   // buffer + busca em voo
    logic [2:0]           w_frm    [NW];
    logic [4:0]           w_fflags [NW];   // armazenado (não acumulado pelas operações)
    logic [63:0]          w_sb     [NW];
    logic [31:0]          w_args [NW], w_group [NW], w_gbase [NW], w_lbase [NW], w_gsize [NW], w_ngroups [NW];
    logic [WID_W-1:0]     w_bar_id [NW];
    logic [WID_W:0]       w_bar_cnt[NW];

    ibe_t                 ib    [NW][2];
    logic                 ib_hd [NW];
    logic [1:0]           ib_n  [NW];

    logic [WID_W:0]       bar_arr [NW];

    // registradores por lane para o fragmento corrente
    logic [NT-1:0][31:0]  fr_l1 [NW], fr_l2 [NW], fr_z [NW], fr_tri [NW];

    logic [63:0]          cyc, instret;

    // banco de registradores: [warp][reg 0..63 (x0..x31, f0..f31)][lane]
    logic [31:0]          rf [NW][64][NT];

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
            sch_req[w] = w_active[w] && !w_lock[w] && (w_alive[w] != 0) && (w_ibc[w] < 2);
        sch_pick = rr_pick(sch_req, sch_last);
    end
    assign sw           = sch_pick[WID_W-1:0];
    assign ic_req_valid = sch_pick[WID_W] && !inval_req;
    wire   sch_fire     = ic_req_valid && ic_req_ready;

    localparam int FMETA_W = WID_W + NT + 32;
    logic                ic_rsp_valid;
    logic [511:0]        ic_rsp_data;
    logic [FMETA_W-1:0]  ic_rsp_meta;
    logic [31:0]         ic_hits, ic_misses;

    // invalidação: um pedido para cada cache
    logic inv_ic_done, inv_dc_done;

    krypton_l1cache #(.SIZE_KB(ICACHE_KB), .WAYS(2), .META_W(FMETA_W), .WRITABLE(0)) u_icache (
        .clk(clk), .rst_n(rst_n),
        .req_valid(ic_req_valid || (inval_req && !inv_ic_done)),
        .req_ready(ic_req_ready),
        .req_op(ic_req_valid ? 2'd0 : 2'd3),
        .req_addr(w_pc[sw]), .req_wdata('0), .req_wmask('0), .req_amo_op(AMO_SWAP),
        .req_meta({sw, w_gmask[sw], w_pc[sw]}),
        .rsp_valid(ic_rsp_valid), .rsp_data(ic_rsp_data), .rsp_meta(ic_rsp_meta),
        .wr_pending(),
        .mreq_valid(ic_mreq_valid), .mreq_ready(ic_mreq_ready), .mreq(ic_mreq),
        .mrsp_valid(ic_mrsp_valid), .mrsp(ic_mrsp),
        .perf_hits(ic_hits), .perf_misses(ic_misses)
    );

    // DECODE
    logic [WID_W-1:0] fw;
    logic [NT-1:0]    fmask;
    logic [31:0]      fpc, finstr;
    dec_t             fdec;
    assign {fw, fmask, fpc} = ic_rsp_meta;
    assign finstr = ic_rsp_data[fpc[5:2]*32 +: 32];
    always_comb begin
        fdec = decode(finstr);
        if (fdec.illegal) begin
            // instrução ilegal: registra o erro e termina as threads
            fdec.fu   = FU_SFU;
            fdec.op   = SFU_EXIT;
            fdec.ctrl = 1'b1;
            fdec.wb   = 1'b0;
            fdec.use_rs1 = 0; fdec.use_rs2 = 0; fdec.use_rs3 = 0;
        end
    end
    wire dec_adv = ic_rsp_valid && !fdec.ctrl;

    // =====================================================================
    // ISSUE
    // =====================================================================
    logic [NW-1:0]    iss_req;
    logic [WID_W:0]   iss_pick;
    logic [WID_W-1:0] iss_last, iw;
    logic             disp_valid, disp_go, disp_free;
    ex_t              disp;
    logic [NUM_FU-1:0] fu_ready;

    function automatic logic hazard(input dec_t d, input logic [63:0] sb);
        return (d.use_rs1 && sb[d.rs1]) || (d.use_rs2 && sb[d.rs2]) ||
               (d.use_rs3 && sb[d.rs3]) || (d.wb && sb[d.rd]);
    endfunction

    always_comb begin
        for (int w = 0; w < NW; w++)
            iss_req[w] = (ib_n[w] != 0) && !hazard(ib[w][ib_hd[w]].d, w_sb[w]);
        iss_pick = rr_pick(iss_req, iss_last);
    end
    assign iw        = iss_pick[WID_W-1:0];
    assign disp_go   = disp_valid && fu_ready[disp.d.fu];
    assign disp_free = !disp_valid || disp_go;
    wire   iss_fire  = iss_pick[WID_W] && disp_free;

    ibe_t  ih;
    assign ih = ib[iw][ib_hd[iw]];

    // =====================================================================
    // WRITEBACK (árbitro entre as unidades)
    // =====================================================================
    logic [NUM_FU-1:0] wb_v, wb_g;
    wb_t               wb_s [NUM_FU];
    logic [2:0]        wb_last;
    // duas portas de escrita no banco de registradores: até 2 resultados por ciclo
    logic              wb_fire, wb_fire2;
    wb_t               wbr, wbr2;
    always_comb begin
        wb_g = '0; wbr = '0; wbr2 = '0; wb_fire = 1'b0; wb_fire2 = 1'b0;
        for (int i = 1; i <= NUM_FU; i++) begin
            int k;
            k = (int'(wb_last) + i) % NUM_FU;
            if (wb_v[k] && !wb_fire) begin
                wb_g[k] = 1'b1; wbr = wb_s[k]; wb_fire = 1'b1;
            end else if (wb_v[k] && !wb_fire2) begin
                wb_g[k] = 1'b1; wbr2 = wb_s[k]; wb_fire2 = 1'b1;
            end
        end
    end

    // =====================================================================
    // Unidades funcionais
    // =====================================================================
    wire go_alu = disp_go && disp.d.fu == FU_ALU;
    wire go_mul = disp_go && disp.d.fu == FU_MUL;
    wire go_div = disp_go && disp.d.fu == FU_DIV;
    wire go_fpu = disp_go && disp.d.fu == FU_FPU;
    wire go_fds = disp_go && disp.d.fu == FU_FDS;
    wire go_lsu = disp_go && disp.d.fu == FU_LSU;
    wire go_sfu = disp_go && disp.d.fu == FU_SFU;

    // ---------------- ALU (1 ciclo) + resolução de desvios ----------------
    logic                alu_v;
    wb_t                 alu_o;
    logic                alu_res;
    logic [NT-1:0][31:0] alu_npc;
    wb_t                 alu_n;

    always_comb begin
        alu_n = '0;
        alu_n.w = disp.w; alu_n.mask = disp.mask; alu_n.rd = disp.d.rd; alu_n.wb = disp.d.wb;
        alu_res = go_alu && disp.d.ctrl;
        for (int l = 0; l < NT; l++) begin
            logic [31:0] a, b, r;
            logic        tk;
            a = disp.a[l];
            b = disp.d.use_imm ? disp.d.imm : disp.b[l];
            case (disp.d.op)
                ALU_ADD:   r = a + b;
                ALU_SUB:   r = a - b;
                ALU_SLL:   r = a << b[4:0];
                ALU_SLT:   r = {31'b0, $signed(a) < $signed(b)};
                ALU_SLTU:  r = {31'b0, a < b};
                ALU_XOR:   r = a ^ b;
                ALU_SRL:   r = a >> b[4:0];
                ALU_SRA:   r = 32'($signed(a) >>> b[4:0]);
                ALU_OR:    r = a | b;
                ALU_AND:   r = a & b;
                ALU_LUI:   r = disp.d.imm;
                ALU_AUIPC: r = disp.pc + disp.d.imm;
                default:   r = disp.pc + 4;   // JAL/JALR (link)
            endcase
            alu_n.data[l] = r;
            b = disp.b[l];
            case (disp.d.op)
                ALU_BEQ:  tk = (a == b);
                ALU_BNE:  tk = (a != b);
                ALU_BLT:  tk = $signed(a) < $signed(b);
                ALU_BGE:  tk = $signed(a) >= $signed(b);
                ALU_BLTU: tk = a < b;
                ALU_BGEU: tk = a >= b;
                default:  tk = 1'b0;
            endcase
            if (disp.d.op == ALU_JAL)       alu_npc[l] = disp.pc + disp.d.imm;
            else if (disp.d.op == ALU_JALR) alu_npc[l] = (a + disp.d.imm) & ~32'd1;
            else                            alu_npc[l] = tk ? disp.pc + disp.d.imm : disp.pc + 4;
        end
    end
    assign fu_ready[FU_ALU] = !alu_v || wb_g[FU_ALU];

    // ---------------- MUL (2 estágios) ----------------
    logic  mul_s1v, mul_v;
    wb_t   mul_s1, mul_o, mul_n;
    always_comb begin
        mul_n = '0;
        mul_n.w = disp.w; mul_n.mask = disp.mask; mul_n.rd = disp.d.rd; mul_n.wb = disp.d.wb;
        for (int l = 0; l < NT; l++) begin
            logic signed [32:0] sa, sb;
            logic signed [65:0] p;
            sa = (disp.d.op == MD_MULHU) ? {1'b0, disp.a[l]} : {disp.a[l][31], disp.a[l]};
            sb = (disp.d.op == MD_MULHU || disp.d.op == MD_MULHSU) ? {1'b0, disp.b[l]} : {disp.b[l][31], disp.b[l]};
            p  = sa * sb;
            mul_n.data[l] = (disp.d.op == MD_MUL) ? p[31:0] : p[63:32];
        end
    end
    wire mul_adv = !mul_v || wb_g[FU_MUL];
    assign fu_ready[FU_MUL] = !mul_s1v || mul_adv;

    // ---------------- DIV/REM (iterativo, 32 ciclos) ----------------
    logic                div_busy, div_v;
    wb_t                 div_o;
    logic [5:0]          div_cnt;
    logic [4:0]          div_op;
    logic [NT-1:0][31:0] div_q, div_r, div_d, div_n0, div_a;
    logic [NT-1:0]       div_neg_q, div_neg_r, div_z;
    wb_t                 div_out;
    assign fu_ready[FU_DIV] = !div_busy && !div_v;
    // resultado final (semântica RISC-V para divisão por zero e estouro)
    always_comb begin
        div_out = div_o;
        for (int l = 0; l < NT; l++) begin
            logic [31:0] q, r;
            q = div_z[l] ? 32'hFFFF_FFFF : (div_neg_q[l] ? -div_q[l] : div_q[l]);
            r = div_z[l] ? div_a[l] : (div_neg_r[l] ? -div_r[l] : div_r[l]);
            div_out.data[l] = (div_op == MD_REM || div_op == MD_REMU) ? r : q;
        end
    end

    // ---------------- FPU (2 estágios) ----------------
    logic  fpu_s1v, fpu_v;
    wb_t   fpu_s1, fpu_o, fpu_n;
    always_comb begin
        fpu_n = '0;
        fpu_n.w = disp.w; fpu_n.mask = disp.mask; fpu_n.rd = disp.d.rd; fpu_n.wb = disp.d.wb;
        for (int l = 0; l < NT; l++) begin
            logic [31:0] a, b, c, r;
            a = disp.a[l]; b = disp.b[l]; c = disp.c[l];
            case (disp.d.op)
                FP_ADD:    r = fp_add(a, b, disp.rm);
                FP_SUB:    r = fp_add(a, {~b[31], b[30:0]}, disp.rm);
                FP_MUL:    r = fp_mul(a, b, disp.rm);
                FP_MADD:   r = fp_fma(a, b, c, disp.rm);
                FP_MSUB:   r = fp_fma(a, b, {~c[31], c[30:0]}, disp.rm);
                FP_NMSUB:  r = fp_fma({~a[31], a[30:0]}, b, c, disp.rm);
                FP_NMADD:  r = fp_fma({~a[31], a[30:0]}, b, {~c[31], c[30:0]}, disp.rm);
                FP_SGNJ:   r = {b[31], a[30:0]};
                FP_SGNJN:  r = {~b[31], a[30:0]};
                FP_SGNJX:  r = {a[31] ^ b[31], a[30:0]};
                FP_MIN:    r = fp_minmax(a, b, 1'b0);
                FP_MAX:    r = fp_minmax(a, b, 1'b1);
                FP_CVTWS:  r = fp_to_int(a, 1'b1, disp.rm);
                FP_CVTWUS: r = fp_to_int(a, 1'b0, disp.rm);
                FP_EQ:     r = {31'b0, fp_eq(a, b)};
                FP_LT:     r = {31'b0, fp_lt(a, b)};
                FP_LE:     r = {31'b0, fp_le(a, b)};
                FP_CLASS:  r = {22'b0, fp_class(a)};
                FP_CVTSW:  r = fp_from_int(a, 1'b1, disp.rm);
                FP_CVTSWU: r = fp_from_int(a, 1'b0, disp.rm);
                default:   r = a;   // FMV.X.W / FMV.W.X
            endcase
            fpu_n.data[l] = r;
        end
    end
    wire fpu_adv = !fpu_v || wb_g[FU_FPU];
    assign fu_ready[FU_FPU] = !fpu_s1v || fpu_adv;

    // ---------------- FDIV/FSQRT ----------------
    logic                fds_busy, fds_done, fds_v, fds_pend;
    logic [NT-1:0][31:0] fds_res;
    wb_t                 fds_o;
    krypton_fdivsqrt #(.NT(NT)) u_fds (
        .clk(clk), .rst_n(rst_n), .start(go_fds), .is_sqrt(disp.d.op == FP_SQRT), .rm(disp.rm),
        .a(disp.a), .b(disp.b), .busy(fds_busy), .done(fds_done), .result(fds_res)
    );
    assign fu_ready[FU_FDS] = !fds_busy && !fds_v && !fds_pend;

    // ---------------- LSU ----------------
    logic                lsu_ov, lsu_busy;
    logic [WID_W-1:0]    lsu_ow;
    logic [NT-1:0]       lsu_omask;
    logic [5:0]          lsu_ord;
    logic                lsu_owb;
    logic [NT-1:0][31:0] lsu_odata;
    logic                dc_req_valid, dc_req_ready, dc_rsp_valid, dc_wr_pending;
    logic [1:0]          dc_req_op;
    logic [31:0]         dc_req_addr;
    logic [511:0]        dc_req_wdata, dc_rsp_data;
    logic [63:0]         dc_req_wmask;
    amo_op_t             dc_req_amo;
    logic [31:0]         dc_hits, dc_misses;

    krypton_lsu #(.NT(NT), .NW(NW), .SMEM_KB(SMEM_KB), .CORE_ID(CORE_ID)) u_lsu (
        .clk(clk), .rst_n(rst_n),
        .cfg_local_base(cfg_local_base), .cfg_stack_log2(cfg_stack_log2),
        .in_valid(go_lsu), .in_ready(fu_ready[FU_LSU]),
        .in_w(disp.w), .in_mask(disp.mask), .in_op(disp.d.op), .in_amo(disp.d.amo_op),
        .in_rd(disp.d.rd), .in_wb(disp.d.wb), .in_base(disp.a), .in_imm(disp.d.imm), .in_wdata(disp.b),
        .out_valid(lsu_ov), .out_ready(wb_g[FU_LSU]), .out_w(lsu_ow), .out_mask(lsu_omask),
        .out_rd(lsu_ord), .out_wb(lsu_owb), .out_data(lsu_odata),
        .dc_req_valid(dc_req_valid), .dc_req_ready(dc_req_ready), .dc_req_op(dc_req_op),
        .dc_req_addr(dc_req_addr), .dc_req_wdata(dc_req_wdata), .dc_req_wmask(dc_req_wmask),
        .dc_req_amo(dc_req_amo), .dc_rsp_valid(dc_rsp_valid), .dc_rsp_data(dc_rsp_data),
        .dc_wr_pending(dc_wr_pending), .busy(lsu_busy)
    );

    krypton_l1cache #(.SIZE_KB(DCACHE_KB), .WAYS(4), .META_W(1), .WRITABLE(1)) u_dcache (
        .clk(clk), .rst_n(rst_n),
        .req_valid(dc_req_valid || (inval_req && !inv_dc_done)),
        .req_ready(dc_req_ready),
        .req_op(dc_req_valid ? dc_req_op : 2'd3),
        .req_addr(dc_req_addr), .req_wdata(dc_req_wdata), .req_wmask(dc_req_wmask),
        .req_amo_op(dc_req_amo), .req_meta(1'b0),
        .rsp_valid(dc_rsp_valid), .rsp_data(dc_rsp_data), .rsp_meta(),
        .wr_pending(dc_wr_pending),
        .mreq_valid(dc_mreq_valid), .mreq_ready(dc_mreq_ready), .mreq(dc_mreq),
        .mrsp_valid(dc_mrsp_valid), .mrsp(dc_mrsp),
        .perf_hits(dc_hits), .perf_misses(dc_misses)
    );

    // ---------------- SFU (CSR, EXIT, BAR, BALLOT, FRAG, ROP) ----------------
    typedef enum logic [1:0] { SF_IDLE, SF_FRAG, SF_ROP } sfst_t;
    sfst_t               sf_st;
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

    function automatic logic [31:0] csr_read(input logic [11:0] c, input int w, input int l);
        case (c)
            CSR_FFLAGS:   return {27'b0, w_fflags[w]};
            CSR_FRM:      return {29'b0, w_frm[w]};
            CSR_FCSR:     return {24'b0, w_frm[w], w_fflags[w]};
            CSR_CYCLE:    return cyc[31:0];
            CSR_CYCLEH:   return cyc[63:32];
            CSR_INSTRET:  return instret[31:0];
            CSR_INSTRETH: return instret[63:32];
            CSR_TID:      return 32'(l);
            CSR_WID:      return 32'(w);
            CSR_CID:      return 32'(CORE_ID);
            CSR_NT:       return 32'(NT);
            CSR_NW:       return 32'(NW);
            CSR_NC:       return 32'(NC);
            CSR_GTID:     return w_gbase[w] + 32'(l);
            CSR_ARGS:     return w_args[w];
            CSR_GROUP:    return w_group[w];
            CSR_LTID:     return w_lbase[w] + 32'(l);
            CSR_GSIZE:    return w_gsize[w];
            CSR_SMEM:     return SMEM_BASE + 32'(w_bar_id[w]) * 32'(SMEM_SLC);
            CSR_STACK:    return LOCAL_BASE + (32'd1 << cfg_stack_log2);
            CSR_NGROUPS:  return w_ngroups[w];
            CSR_FRAG_L1:  return fr_l1[w][l];
            CSR_FRAG_L2:  return fr_l2[w][l];
            CSR_FRAG_Z:   return fr_z[w][l];
            CSR_FRAG_TRI: return fr_tri[w][l];
            default:      return 32'd0;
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
    assign rop_pos        = sf_x.a;
    assign rop_color      = sf_x.b;
    // KR.ROP sem profundidade explícita usa o z interpolado do fragmento (late-Z/discard)
    assign rop_depth      = sf_x.d.imm[0] ? sf_x.c : fr_z[sf_x.w];
    assign rop_has_depth  = 1'b1;

    // resolução de controle pela SFU (combinacional no despacho)
    logic             bar_hit;
    logic [WID_W:0]   bar_n;
    always_comb begin
        logic [NT-1:0] others, same;
        sfu_res  = 1'b0;
        sfu_exit = 1'b0;
        sfu_rw   = disp.w;
        sfu_rmask = disp.mask;
        sfu_rpc  = disp.pc;
        bar_rel  = '0;
        bar_hit  = 1'b0;
        bar_n    = bar_arr[w_bar_id[disp.w]] + 1;
        // ponto de reconvergência: há threads vivas, não estacionadas, fora deste grupo?
        others = w_alive[disp.w] & ~w_park[disp.w] & ~disp.mask;
        for (int l = 0; l < NT; l++) same[l] = w_park[disp.w][l] && (w_tpc[disp.w][l] == disp.pc);
        sync_m    = disp.mask | same;
        sync_park = go_sfu && (disp.d.op == SFU_FRAG || disp.d.op == SFU_BAR) && (others != 0);
        if (go_sfu && !sync_park) begin
            case (disp.d.op)
                SFU_EXIT: begin sfu_res = 1'b1; sfu_exit = 1'b1; end
                SFU_BAR: begin
                    sfu_rmask = sync_m;
                    if (bar_n == w_bar_cnt[disp.w]) begin
                        bar_hit = 1'b1;
                        sfu_res = 1'b1;
                        for (int w = 0; w < NW; w++)
                            if (w_barw[w] && w_bar_id[w] == w_bar_id[disp.w]) bar_rel[w] = 1'b1;
                    end
                end
                SFU_CSRRW, SFU_CSRRS, SFU_CSRRC: sfu_res = disp.d.ctrl;   // leitura pura já avançou no decode
                default: ;
            endcase
        end
    end

    // ---------------- TEX ----------------
    assign tex_req_valid = disp_valid && disp.d.fu == FU_TEX;
    assign tex_req_w     = disp.w;
    assign tex_req_rd    = disp.d.rd;
    assign tex_req_mask  = disp.mask;
    assign tex_req_op    = disp.d.op;
    assign tex_req_u     = disp.a;
    assign tex_req_v     = disp.b;
    assign tex_req_desc  = disp.c;
    assign fu_ready[FU_TEX] = tex_req_ready;
    assign tex_rsp_ready = wb_g[FU_TEX];

    // fontes de writeback
    always_comb begin
        wb_v[FU_ALU] = alu_v;  wb_s[FU_ALU] = alu_o;
        wb_v[FU_MUL] = mul_v;  wb_s[FU_MUL] = mul_o;
        wb_v[FU_DIV] = div_v;  wb_s[FU_DIV] = div_out;
        wb_v[FU_FPU] = fpu_v;  wb_s[FU_FPU] = fpu_o;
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
    function automatic void min_pc(input logic [NT-1:0] alive, input logic [NT-1:0] park,
                                   input logic [NT-1:0][31:0] tpc,
                                   output logic [31:0] mpc, output logic [NT-1:0] mm);
        logic [NT-1:0] cand;
        // threads executáveis; se todas estiverem estacionadas, o grupo estacionado de menor PC
        cand = ((alive & ~park) != 0) ? (alive & ~park) : alive;
        mpc = 32'hFFFF_FFFF;
        for (int l = 0; l < NT; l++) if (cand[l] && tpc[l] < mpc) mpc = tpc[l];
        for (int l = 0; l < NT; l++) mm[l] = cand[l] && (tpc[l] == mpc);
    endfunction

    // =====================================================================
    // Estado sequencial
    // =====================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_active <= '0; w_lock <= '0; w_barw <= '0;
            for (int w = 0; w < NW; w++) begin
                w_infl[w] <= '0; w_ibc[w] <= '0; ib_n[w] <= '0; ib_hd[w] <= '0;
                w_sb[w] <= '0; bar_arr[w] <= '0; w_alive[w] <= '0; w_park[w] <= '0;
            end
            sch_last <= '0; iss_last <= '0; wb_last <= '0;
            disp_valid <= 1'b0;
            alu_v <= 1'b0; mul_s1v <= 1'b0; mul_v <= 1'b0; div_busy <= 1'b0; div_v <= 1'b0;
            fpu_s1v <= 1'b0; fpu_v <= 1'b0; fds_v <= 1'b0; fds_pend <= 1'b0;
            sf_st <= SF_IDLE; sfu_v <= 1'b0;
            err_valid <= 1'b0;
            cyc <= '0; instret <= '0;
            perf_instrs <= '0; perf_active_cycles <= '0;
            inv_ic_done <= 1'b0; inv_dc_done <= 1'b0;
        end else begin
            cyc <= cyc + 1;
            if (w_active != 0) perf_active_cycles <= perf_active_cycles + 1;
            if (err_clear) err_valid <= 1'b0;

            // invalidação das L1
            if (!inval_req) begin
                inv_ic_done <= 1'b0; inv_dc_done <= 1'b0;
            end else begin
                if (!ic_req_valid && ic_req_ready) inv_ic_done <= 1'b1;
                if (!dc_req_valid && dc_req_ready) inv_dc_done <= 1'b1;
            end

            // ---------------- SCHED ----------------
            if (sch_fire) begin
                sch_last   <= sw;
                w_lock[sw] <= 1'b1;
            end

            // ---------------- ISSUE ----------------
            if (iss_fire) begin
                iss_last <= iw;
                instret  <= instret + 1;
                perf_instrs <= perf_instrs + 1;
                disp_valid <= 1'b1;
                disp.w     <= iw;
                disp.mask  <= ih.mask;
                disp.pc    <= ih.pc;
                disp.instr <= ih.instr;
                disp.d     <= ih.d;
                disp.rm    <= (ih.d.rm == 3'd7) ? w_frm[iw] : ih.d.rm;
                for (int l = 0; l < NT; l++) begin
                    disp.a[l] <= (ih.d.rs1 == 6'd0) ? 32'd0 : rf[iw][ih.d.rs1][l];
                    disp.b[l] <= (ih.d.rs2 == 6'd0) ? 32'd0 : rf[iw][ih.d.rs2][l];
                    disp.c[l] <= (ih.d.rs3 == 6'd0) ? 32'd0 : rf[iw][ih.d.rs3][l];
                end
                if (ih.d.csr_imm) begin
                    for (int l = 0; l < NT; l++) disp.a[l] <= ih.d.imm;
                end
            end else if (disp_go) begin
                disp_valid <= 1'b0;
            end

            // ---------------- WRITEBACK ----------------
            if (wb_fire) begin
                for (int k = 0; k < NUM_FU; k++) if (wb_g[k]) wb_last <= 3'(k);
                if (wbr.wb)
                    for (int l = 0; l < NT; l++)
                        if (wbr.mask[l]) rf[wbr.w][wbr.rd][l] <= wbr.data[l];
            end
            if (wb_fire2 && wbr2.wb)
                for (int l = 0; l < NT; l++)
                    if (wbr2.mask[l]) rf[wbr2.w][wbr2.rd][l] <= wbr2.data[l];

            // ---------------- ALU ----------------
            if (go_alu) begin
                alu_v <= 1'b1; alu_o <= alu_n;
            end else if (wb_g[FU_ALU]) alu_v <= 1'b0;

            // ---------------- MUL ----------------
            if (mul_adv) begin
                mul_v <= mul_s1v;
                mul_o <= mul_s1;
            end
            if (go_mul) begin
                mul_s1v <= 1'b1; mul_s1 <= mul_n;
            end else if (mul_adv) mul_s1v <= 1'b0;

            // ---------------- DIV ----------------
            if (go_div) begin
                div_busy <= 1'b1;
                div_cnt  <= 6'd32;
                div_op   <= disp.d.op;
                div_o.w <= disp.w; div_o.mask <= disp.mask; div_o.rd <= disp.d.rd; div_o.wb <= disp.d.wb;
                for (int l = 0; l < NT; l++) begin
                    logic sgn, sa, sb;
                    sgn = (disp.d.op == MD_DIV || disp.d.op == MD_REM);
                    sa  = sgn && disp.a[l][31];
                    sb  = sgn && disp.b[l][31];
                    div_n0[l]    <= sa ? -disp.a[l] : disp.a[l];
                    div_d[l]     <= sb ? -disp.b[l] : disp.b[l];
                    div_q[l]     <= '0;
                    div_r[l]     <= '0;
                    div_neg_q[l] <= sa ^ sb;
                    div_neg_r[l] <= sa;
                    div_z[l]     <= (disp.b[l] == 0);
                    div_a[l]     <= disp.a[l];
                end
            end else if (div_busy) begin
                for (int l = 0; l < NT; l++) begin
                    logic [32:0] r2;
                    r2 = {div_r[l], div_n0[l][31]};
                    div_n0[l] <= div_n0[l] << 1;
                    if (r2 >= {1'b0, div_d[l]}) begin
                        div_r[l] <= 32'(r2 - {1'b0, div_d[l]});
                        div_q[l] <= {div_q[l][30:0], 1'b1};
                    end else begin
                        div_r[l] <= r2[31:0];
                        div_q[l] <= {div_q[l][30:0], 1'b0};
                    end
                end
                div_cnt <= div_cnt - 1;
                if (div_cnt == 1) begin
                    div_busy <= 1'b0;
                    div_v    <= 1'b1;
                end
            end
            if (div_v && !div_busy && wb_g[FU_DIV]) div_v <= 1'b0;

            // ---------------- FPU ----------------
            if (fpu_adv) begin
                fpu_v <= fpu_s1v;
                fpu_o <= fpu_s1;
            end
            if (go_fpu) begin
                fpu_s1v <= 1'b1; fpu_s1 <= fpu_n;
            end else if (fpu_adv) fpu_s1v <= 1'b0;

            // ---------------- FDIV/FSQRT ----------------
            if (go_fds) begin
                fds_pend <= 1'b1;
                fds_o.w <= disp.w; fds_o.mask <= disp.mask; fds_o.rd <= disp.d.rd; fds_o.wb <= disp.d.wb;
            end
            if (fds_done) begin
                fds_pend <= 1'b0;
                fds_v    <= 1'b1;
                fds_o.data <= fds_res;
            end else if (wb_g[FU_FDS]) fds_v <= 1'b0;

            // ---------------- SFU ----------------
            if (wb_g[FU_SFU]) sfu_v <= 1'b0;
            if (go_sfu && sync_park) begin
                // grupo estacionado: completa sem efeito (máscara vazia libera o scoreboard)
                sfu_o.w <= disp.w; sfu_o.mask <= '0; sfu_o.rd <= disp.d.rd; sfu_o.wb <= disp.d.wb;
                sfu_v <= 1'b1;
            end else if (go_sfu) begin
                sfu_o.w <= disp.w; sfu_o.mask <= disp.mask; sfu_o.rd <= disp.d.rd; sfu_o.wb <= disp.d.wb;
                case (disp.d.op)
                    SFU_CSRRW, SFU_CSRRS, SFU_CSRRC: begin
                        logic [31:0] old, src, nv;
                        int          fl;
                        fl  = first_lane(disp.mask);
                        old = csr_read(disp.d.csr, int'(disp.w), fl);
                        src = disp.a[fl];
                        nv  = (disp.d.op == SFU_CSRRW) ? src :
                              (disp.d.op == SFU_CSRRS) ? (old | src) : (old & ~src);
                        for (int l = 0; l < NT; l++) sfu_o.data[l] <= csr_read(disp.d.csr, int'(disp.w), l);
                        if (!(disp.d.op != SFU_CSRRW && disp.d.use_rs1 && disp.d.rs1 == 0) &&
                            !(disp.d.op != SFU_CSRRW && disp.d.csr_imm && disp.d.imm == 0)) begin
                            if (disp.d.csr == CSR_FRM)    w_frm[disp.w] <= nv[2:0];
                            if (disp.d.csr == CSR_FFLAGS) w_fflags[disp.w] <= nv[4:0];
                            if (disp.d.csr == CSR_FCSR) begin
                                w_frm[disp.w] <= nv[7:5]; w_fflags[disp.w] <= nv[4:0];
                            end
                        end
                        sfu_v <= 1'b1;
                    end
                    SFU_EXIT: begin
                        if (disp.d.illegal && !err_valid) begin
                            err_valid <= 1'b1;
                            err_pc    <= disp.pc;
                            err_instr <= disp.instr;
                            err_w     <= disp.w;
                        end
                        sfu_v <= 1'b1;
                    end
                    SFU_BAR: begin
                        if (bar_hit) bar_arr[w_bar_id[disp.w]] <= '0;
                        else begin
                            bar_arr[w_bar_id[disp.w]] <= bar_n;
                            w_barw[disp.w] <= 1'b1;
                            w_barm[disp.w] <= sync_m;
                        end
                        sfu_o.mask <= sync_m;
                        sfu_v <= 1'b1;
                    end
                    SFU_BALLOT: begin
                        logic [31:0] bm;
                        bm = '0;
                        for (int l = 0; l < NT; l++) if (disp.mask[l] && disp.a[l] != 0) bm[l] = 1'b1;
                        for (int l = 0; l < NT; l++) sfu_o.data[l] <= bm;
                        sfu_v <= 1'b1;
                    end
                    SFU_FRAG: begin
                        sf_st <= SF_FRAG; sf_x <= disp; sf_x.mask <= sync_m;
                        sfu_o.mask <= sync_m;
                    end
                    SFU_ROP:  begin sf_st <= SF_ROP;  sf_x <= disp; end
                    default:  sfu_v <= 1'b1;
                endcase
            end
            if (fr_res) begin
                for (int l = 0; l < NT; l++) begin
                    sfu_o.data[l] <= frag_pos[l];
                    fr_l1[sf_x.w][l]  <= frag_l1[l];
                    fr_l2[sf_x.w][l]  <= frag_l2[l];
                    fr_z[sf_x.w][l]   <= frag_z[l];
                    fr_tri[sf_x.w][l] <= frag_tri[l];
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
            if (sf_st == SF_ROP && rop_ready) begin
                sfu_v <= 1'b1;
                sf_st <= SF_IDLE;
            end

            // ---------------- Estado dos warps ----------------
            for (int w = 0; w < NW; w++) begin
                logic                ev, ex;
                logic [NT-1:0]       m, alive, setp, clrp, park;
                logic [NT-1:0][31:0] npc, tpc;
                logic [31:0]         mpc;
                logic [NT-1:0]       mm;
                ev = 1'b0; ex = 1'b0; m = '0; npc = '0; setp = '0; clrp = '0;
                if (dec_adv && fw == WID_W'(w)) begin
                    ev = 1'b1; m = fmask;
                    for (int l = 0; l < NT; l++) npc[l] = fpc + 4;
                end else if (alu_res && disp.w == WID_W'(w)) begin
                    ev = 1'b1; m = disp.mask; npc = alu_npc;
                end else if (sfu_res && sfu_rw == WID_W'(w)) begin
                    ev = 1'b1; m = sfu_rmask; ex = sfu_exit; clrp = sfu_rmask;
                    for (int l = 0; l < NT; l++) npc[l] = sfu_rpc + 4;
                end else if (sync_park && disp.w == WID_W'(w)) begin
                    ev = 1'b1; setp = disp.mask;              // PCs não mudam
                end else if (fr_res && sf_x.w == WID_W'(w)) begin
                    ev = 1'b1; m = sf_x.mask; clrp = sf_x.mask;
                    for (int l = 0; l < NT; l++) npc[l] = sf_x.pc + 4;
                end else if (fr_retry && sf_x.w == WID_W'(w)) begin
                    ev = 1'b1;                                // PCs não mudam: refaz o KR.FRAG
                end else if (bar_rel[w]) begin
                    ev = 1'b1; m = w_barm[w]; clrp = w_barm[w];
                    for (int l = 0; l < NT; l++) npc[l] = w_pc[w] + 4;
                end
                if (ev) begin
                    alive = ex ? (w_alive[w] & ~m) : w_alive[w];
                    park  = (w_park[w] | setp) & ~clrp & alive;
                    for (int l = 0; l < NT; l++) tpc[l] = m[l] ? npc[l] : w_tpc[w][l];
                    min_pc(alive, park, tpc, mpc, mm);
                    w_park[w]  <= park;
                    w_alive[w] <= alive;
                    w_tpc[w]   <= tpc;
                    w_pc[w]    <= mpc;
                    w_gmask[w] <= mm;
                    w_lock[w]  <= 1'b0;
                    w_barw[w]  <= 1'b0;
                end

                // buffer de instruções / contadores
                begin
                    logic push, pop;
                    logic [4:0] infl;
                    push = ic_rsp_valid && fw == WID_W'(w);
                    pop  = iss_fire && iw == WID_W'(w);
                    if (push) ib[w][ib_hd[w] ^ ib_n[w][0]] <= '{mask: fmask, pc: fpc, instr: finstr, d: fdec};
                    if (pop) ib_hd[w] <= !ib_hd[w];
                    ib_n[w] <= ib_n[w] + (push ? 2'd1 : 2'd0) - (pop ? 2'd1 : 2'd0);
                    w_ibc[w] <= w_ibc[w] + ((sch_fire && sw == WID_W'(w)) ? 2'd1 : 2'd0) - (pop ? 2'd1 : 2'd0);
                    infl = w_infl[w] + (pop ? 5'd1 : 5'd0) - ((wb_fire && wbr.w == WID_W'(w)) ? 5'd1 : 5'd0)
                         - ((wb_fire2 && wbr2.w == WID_W'(w)) ? 5'd1 : 5'd0);
                    w_infl[w] <= infl;
                    // scoreboard
                    begin
                        logic [63:0] sb;
                        sb = w_sb[w];
                        if (wb_fire && wbr.w == WID_W'(w) && wbr.wb) sb[wbr.rd] = 1'b0;
                        if (wb_fire2 && wbr2.w == WID_W'(w) && wbr2.wb) sb[wbr2.rd] = 1'b0;
                        if (pop && ih.d.wb) sb[ih.d.rd] = 1'b1;
                        w_sb[w] <= sb;
                    end
                    // fim do warp
                    if (w_active[w] && w_alive[w] == 0 && w_infl[w] == 0 && w_ibc[w] == 0 && ib_n[w] == 0)
                        w_active[w] <= 1'b0;
                end

                // lançamento
                if (launch_valid && launch_wid == WID_W'(w)) begin
                    w_active[w]  <= 1'b1;
                    w_lock[w]    <= 1'b0;
                    w_barw[w]    <= 1'b0;
                    w_alive[w]   <= launch_mask;
                    w_park[w]    <= '0;
                    for (int l = 0; l < NT; l++) w_tpc[w][l] <= launch_pc;
                    w_pc[w]      <= launch_pc;
                    w_gmask[w]   <= launch_mask;
                    w_frm[w]     <= 3'd0;
                    w_fflags[w]  <= 5'd0;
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
            if (iss_fire) pf_issue <= pf_issue + 1;
            else if (!iss_pick[WID_W]) pf_noready <= pf_noready + 1;
            else pf_dispstall <= pf_dispstall + 1;
            if (disp_valid && !disp_go) pf_fu_stall[disp.d.fu] <= pf_fu_stall[disp.d.fu] + 1;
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
            $display("[%0d] core%0d sf_st=%0d disp_v=%0d fu=%0d lsu_busy=%0d", cyc, CORE_ID, sf_st, disp_valid, disp.d.fu, lsu_busy);
            for (int w = 0; w < NW; w++)
                if (w_active[w])
                    $display("   w%0d lock=%0d barw=%0d alive=%h park=%h pc=%h gmask=%h ibc=%0d ibn=%0d infl=%0d sb=%h",
                             w, w_lock[w], w_barw[w], w_alive[w], w_park[w], w_pc[w], w_gmask[w], w_ibc[w], ib_n[w], w_infl[w], w_sb[w]);
        end
    end
`endif

    assign inval_done = inv_ic_done && inv_dc_done;
    assign warp_busy = w_active;
    assign idle      = (w_active == 0) && !lsu_busy && !disp_valid;
    assign perf_ic_miss = ic_misses;
    assign perf_dc_miss = dc_misses;

endmodule
