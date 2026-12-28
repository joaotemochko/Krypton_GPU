`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_cp
 * @brief Processador de comandos + dispatcher de workgroups.
 *
 *  O driver (nos núcleos RISC-V Nebula/Supernova) escreve comandos de 32 B num ring buffer
 *  na memória e atualiza RB_WPTR. O CP lê e executa os comandos em ordem; cada
 *  comando só começa após o anterior terminar.
 *
 *   w0[7:0] opcode   w0[31:8] flags
 *   0x01 DISPATCH  w1 pc, w2 args, w3 nº de workgroups, w4 threads por workgroup;
 *                  flag[0] = assíncrono: o comando seguinte não espera este terminar. Uma
 *                  sequência de DISPATCHs assíncronos roda sobreposta; o primeiro comando
 *                  que não for DISPATCH, ou o fim de um DISPATCH comum, espera todos.
 *   0x02 DRAW      w1 tri_base, w2 tri_count, w3 rt_desc, w4 fs_pc, w5 fs_args,
 *                  w6 bin_pool, w7 bin_pool_size
 *   0x03 FENCE     w1 endereço, w2 valor; flag[0] = gera IRQ.
 *                  Antes de escrever: flush+invalidação do L2 (resultados visíveis
 *                  à CPU e dados novos da CPU visíveis à GPU).
 *   0x04 CACHE     flag[0] flush L2, flag[1] invalida L2, flag[2] invalida L1s
 *
 *  DISPATCH: invalida as L1 (exceto se sobreposto a um assíncrono) e distribui os workgroups (round-robin) entre os
 *  núcleos com um bloco alinhado de warps livres. Workgroup = W warps (potência
 *  de 2 >= threads/NT); recebe W fatias de memória compartilhada e uma barreira.
 */
module krypton_cp
    import krypton_pkg::*;
#(
    parameter int NC = 4,
    parameter int NW = 8,
    parameter int NT = 8
)(
    input  wire                     clk,
    input  wire                     rst_n,

    // registradores
    input  wire  [31:0]             rb_base,
    input  wire  [31:0]             rb_size,
    input  wire  [31:0]             rb_wptr,
    output logic [31:0]             rb_rptr,
    input  wire                     rb_reset,      // zera rptr e aborta
    input  wire                     halt,          // erro: para de processar
    output logic                    busy,
    output logic                    fence_irq,
    output logic [31:0]             fence_value,

    // cliente de memória (não cacheado)
    output logic                    m_rd_valid,
    input  wire                     m_rd_ready,
    output logic [31:0]             m_rd_addr,
    input  wire                     m_rsp_valid,
    input  wire  [511:0]            m_rsp_data,
    output logic                    m_wr_valid,
    input  wire                     m_wr_ready,
    output logic [31:0]             m_wr_addr,
    output logic [511:0]            m_wr_data,
    output logic [63:0]             m_wr_strb,
    input  wire                     m_wr_ack,

    // L2 e L1
    output logic                    l2_flush,
    output logic                    l2_inval,
    input  wire                     l2_flush_done,
    input  wire                     l2_busy,
    output logic                    l1_inval,
    input  wire  [NC-1:0]           l1_inval_done,

    // núcleos
    input  wire  [NC-1:0][NW-1:0]   warp_busy,
    input  wire  [NC-1:0]           core_idle,
    output logic [NC-1:0]           launch_valid,
    output logic [$clog2(NW)-1:0]   launch_wid,
    output logic [31:0]             launch_pc,
    output logic [NT-1:0]           launch_mask,
    output logic [31:0]             launch_args,
    output logic [31:0]             launch_group,
    output logic [31:0]             launch_gbase,
    output logic [31:0]             launch_lbase,
    output logic [31:0]             launch_gsize,
    output logic [31:0]             launch_ngroups,
    output logic [$clog2(NW)-1:0]   launch_bar_id,
    output logic [$clog2(NW):0]     launch_bar_cnt,

    // gráficos
    output logic                    draw_start,
    output logic [31:0]             draw_args [7],
    input  wire                     draw_binned,   // binning concluído: lançar os warps de FS
    input  wire                     draw_done,     // rasterização/ROP concluídos
    input  wire                     gfx_idle,

    output logic [31:0]             perf_cmds,
    output logic                    cmd_err         // comando inválido (pegajoso até o reset)
);
    localparam int WID_W = $clog2(NW);
    localparam int CW    = (NC > 1) ? $clog2(NC) : 1;

    typedef enum logic [3:0] {
        S_IDLE, S_FETCH, S_WAITL, S_EXEC, S_INVAL, S_DISP, S_DRAIN, S_FLUSH, S_FWR, S_FACK,
        S_DRAW_BIN, S_DRAW_RUN, S_DONE
    } st_t;
    st_t st;

    logic [255:0]  cmd, cmd2;
    logic          have2, two;                   // a linha lida trouxe também o comando seguinte
    logic          async_out;                    // há DISPATCH assíncrono em andamento
    wire  [31:0]   w0 = cmd[31:0];
    wire  [7:0]    opc = w0[7:0];
    logic [31:0]   cw [8];                       // palavras do comando
    always_comb for (int i = 0; i < 8; i++) cw[i] = cmd[i*32 +: 32];

    // ---------------- dispatcher ----------------
    logic [31:0]   d_pc, d_args, d_ngroups, d_gsize;
    logic [31:0]   d_group;          // próximo workgroup
    logic [WID_W:0] d_wpg;           // warps por workgroup (potência de 2)
    logic [WID_W:0] d_need;          // warps realmente usados
    logic [WID_W:0] d_j;             // warp corrente do grupo em lançamento
    logic [CW-1:0] d_core, d_rr;
    logic [WID_W-1:0] d_base;
    logic          d_launching, d_gap;

    // procura núcleo/bloco livre
    logic          f_ok;
    logic [CW-1:0] f_core;
    logic [WID_W-1:0] f_base;
    always_comb begin
        f_ok = 1'b0; f_core = '0; f_base = '0;
        for (int i = 1; i <= NC; i++) begin
            int c;
            c = (int'(d_rr) + i) % NC;
            for (int b = 0; b < NW; b += 1) begin
                logic fr;
                fr = 1'b0;
                if (!f_ok && (b % int'(d_wpg)) == 0) begin
                    fr = 1'b1;  // bloco livre?
                    for (int k = 0; k < NW; k++)
                        if (k >= b && k < b + int'(d_wpg) && warp_busy[c][k]) fr = 1'b0;
                    if (fr) begin f_ok = 1'b1; f_core = CW'(c); f_base = WID_W'(b); end
                end
            end
        end
    end

    // máscara de threads do warp d_j
    logic [NT-1:0] l_mask;
    always_comb begin
        for (int l = 0; l < NT; l++) l_mask[l] = (32'(d_j) * NT + l) < d_gsize;
    end

    always_comb begin
        launch_valid   = '0;
        if (st == S_DISP && d_launching) launch_valid[d_core] = 1'b1;
        launch_wid     = d_base + WID_W'(d_j);
        launch_pc      = d_pc;
        launch_mask    = l_mask;
        launch_args    = d_args;
        launch_group   = d_group;
        launch_lbase   = 32'(d_j) * NT;
        launch_gbase   = d_group * d_gsize + 32'(d_j) * NT;
        launch_gsize   = d_gsize;
        launch_ngroups = d_ngroups;
        launch_bar_id  = d_base;
        launch_bar_cnt = d_need;
    end

    // ---------------- memória ----------------
    wire [31:0] rd_ptr_addr = rb_base + rb_rptr;
    assign m_rd_valid = (st == S_FETCH);
    assign m_rd_addr  = {rd_ptr_addr[31:6], 6'b0};
    assign m_wr_valid = (st == S_FWR);
    assign m_wr_addr  = {cw[1][31:6], 6'b0};
    always_comb begin
        m_wr_data = '0; m_wr_strb = '0;
        m_wr_data[cw[1][5:2]*32 +: 32] = cw[2];
        m_wr_strb[cw[1][5:2]*4 +: 4]   = 4'hF;
    end

    assign busy = (st != S_IDLE) || (rb_rptr != rb_wptr);

    wire all_idle = (&core_idle) && !l2_busy && gfx_idle;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; rb_rptr <= '0;
            l2_flush <= 1'b0; l2_inval <= 1'b0; l1_inval <= 1'b0;
            fence_irq <= 1'b0; fence_value <= '0; draw_start <= 1'b0;
            d_launching <= 1'b0; d_rr <= '0; perf_cmds <= '0; cmd_err <= 1'b0;
            have2 <= 1'b0; two <= 1'b0; async_out <= 1'b0;
        end else begin
            fence_irq  <= 1'b0;
            draw_start <= 1'b0;
            if (rb_reset) begin
                st <= S_IDLE; rb_rptr <= '0;
                l2_flush <= 1'b0; l1_inval <= 1'b0; d_launching <= 1'b0; have2 <= 1'b0; async_out <= 1'b0;
            end else case (st)
                // o segundo comando da linha só vale se já tinha sido publicado quando ela foi lida
                S_IDLE: if (rb_rptr != rb_wptr && !halt) begin
                    if (have2) begin cmd <= cmd2; have2 <= 1'b0; st <= S_EXEC; end
                    else begin
                        two <= !rd_ptr_addr[5] && ((rb_rptr + 32) & (rb_size - 1)) != rb_wptr;
                        st  <= S_FETCH;
                    end
                end
                S_FETCH: if (m_rd_ready) st <= S_WAITL;
                S_WAITL: if (m_rsp_valid) begin
                    cmd  <= m_rsp_data[rd_ptr_addr[5] * 256 +: 256];
                    cmd2 <= m_rsp_data[511:256]; have2 <= two;
                    st   <= S_EXEC;
                end
                S_EXEC: if (async_out && opc != 8'h01) begin
                    if (all_idle) async_out <= 1'b0;
                end else begin
                    perf_cmds <= perf_cmds + 1;
                    rb_rptr <= (rb_rptr + 32) & (rb_size - 1);
                    case (opc)
                        8'h01: begin
                            d_pc <= cw[1]; d_args <= cw[2]; d_ngroups <= cw[3]; d_gsize <= cw[4];
                            d_group <= '0;
                            begin
                                int need, p2;
                                need = (int'(cw[4]) + NT - 1) / NT;
                                if (need < 1) need = 1;
                                if (need > NW) need = NW;
                                p2 = 1;
                                for (int i = 0; i < WID_W; i++) if (p2 < need) p2 = p2 * 2;
                                d_need <= (WID_W+1)'(need);
                                d_wpg  <= (WID_W+1)'(p2);
                            end
                            if (cw[4] == 0 || cw[4] > NW * NT) begin
                                cmd_err <= 1'b1;            // workgroup não cabe num núcleo
                                st <= S_IDLE;
                            end else begin
                                d_gap <= 1'b1; d_launching <= 1'b0;
                                if (cw[3] == 0) st <= S_IDLE;
                                else if (async_out) st <= S_DISP;   // sobreposto: as L1 continuam válidas
                                else begin l1_inval <= 1'b1; st <= S_INVAL; end
                            end
                        end
                        8'h02: begin
                            for (int i = 0; i < 7; i++) draw_args[i] <= cw[i + 1];
                            // FS: um warp por "workgroup" em todos os warps de todos os núcleos
                            d_pc <= cw[4]; d_args <= cw[5]; d_ngroups <= NC * NW; d_gsize <= NT;
                            d_group <= '0; d_need <= 1; d_wpg <= 1;
                            l1_inval <= 1'b1;
                            st <= S_DRAW_BIN;
                        end
                        8'h03: begin
                            l2_flush <= 1'b1; l2_inval <= 1'b1;
                            st <= S_FLUSH;
                        end
                        8'h04: begin
                            if (w0[8] || w0[9]) begin
                                l2_flush <= 1'b1; l2_inval <= w0[9];
                            end
                            if (w0[10]) l1_inval <= 1'b1;
                            st <= (w0[8] || w0[9]) ? S_FLUSH : (w0[10] ? S_INVAL : S_IDLE);
                            d_ngroups <= '0;
                        end
                        8'h00: st <= S_IDLE;
                        default: begin cmd_err <= 1'b1; st <= S_IDLE; end
                    endcase
                end
                S_INVAL: if (&l1_inval_done) begin
                    l1_inval <= 1'b0;
                    st <= (d_ngroups == 0) ? S_IDLE : S_DISP;
                    d_launching <= 1'b0; d_gap <= 1'b1;
                end
                S_DISP: begin
                    if (d_launching) begin
                        if (d_j + 1 == d_need) begin
                            d_launching <= 1'b0; d_gap <= 1'b1;
                            d_group <= d_group + 1;
                        end else d_j <= d_j + 1;
                    end else if (d_gap) begin
                        d_gap <= 1'b0;                    // espera os warps aparecerem ocupados
                    end else if (d_group == d_ngroups) begin
                        if (opc == 8'h01 && w0[8]) begin async_out <= 1'b1; st <= S_IDLE; end
                        else st <= S_DRAIN;
                    end else if (f_ok) begin
                        d_launching <= 1'b1;
                        d_core <= f_core; d_base <= f_base; d_rr <= f_core; d_j <= '0;
                    end
                end
                S_DRAIN: if (all_idle) begin async_out <= 1'b0; st <= S_IDLE; end
                S_FLUSH: if (l2_flush_done) begin
                    l2_flush <= 1'b0; l2_inval <= 1'b0;
                    if (opc == 8'h03) st <= S_FWR;
                    else st <= w0[10] ? S_INVAL : S_IDLE;
                end
                S_FWR: if (m_wr_ready) st <= S_FACK;
                S_FACK: if (m_wr_ack) begin
                    fence_value <= cw[2];
                    fence_irq   <= w0[8];
                    st <= S_IDLE;
                end
                S_DRAW_BIN: begin
                    if (&l1_inval_done) l1_inval <= 1'b0;
                    if (!l1_inval) begin draw_start <= 1'b1; st <= S_DRAW_RUN; end
                end
                S_DRAW_RUN: begin
                    // lança os warps de FS assim que o binning termina
                    if (draw_binned) begin
                        st <= S_DISP; d_launching <= 1'b0; d_gap <= 1'b1;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end

endmodule
