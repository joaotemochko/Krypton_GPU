`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_regs
 * @brief Banco de registradores da GPU (escravo AXI4-Lite, 32 bits).
 *
 *  0x000 ID          RO  0x4B525931 ("KRY1")
 *  0x004 CONFIG      RO  [7:0] núcleos, [15:8] warps/núcleo, [23:16] threads/warp, [31:24] bancos L2
 *  0x008 STATUS      RO  [0] ocupada, [1] erro de instrução, [2] falta de MMU, [3] erro AXI,
 *                        [4] comando inválido
 *  0x00C CONTROL     WO  [0] reset por software, [1] limpa erros
 *  0x010 RB_BASE     RW  endereço (VA da GPU) do ring buffer, alinhado a 64 B
 *  0x014 RB_SIZE     RW  tamanho em bytes (potência de 2, múltiplo de 64)
 *  0x018 RB_WPTR     RW  ponteiro de escrita (CPU) — "doorbell"
 *  0x01C RB_RPTR     RO  ponteiro de leitura (GPU)
 *  0x020 IRQ_STATUS  W1C [0] fence, [1] erro, [2] falta de MMU
 *  0x024 IRQ_ENABLE  RW
 *  0x028 FENCE_VALUE RO  valor do último FENCE concluído
 *  0x02C LOCAL_BASE  RW  VA da área de pilhas (NC*NW*NT*2^STACK_LOG2 bytes)
 *  0x030 STACK_LOG2  RW  log2 do tamanho da pilha por thread
 *  0x034 MEM_BASE_LO RW  base física (MMU desligada: PA = MEM_BASE + VA)
 *  0x038 MEM_BASE_HI RW
 *  0x03C MMU_CTRL    RW  [0] habilita; escrever [1]=1 invalida a TLB
 *  0x040 MMU_ROOT_LO RW  endereço físico da tabela raiz Sv39
 *  0x044 MMU_ROOT_HI RW
 *  0x048 MMU_FAULT_VA    RO
 *  0x04C MMU_FAULT_CAUSE RO
 *  0x050 ERR_PC      RO  instrução ilegal: PC
 *  0x054 ERR_INSTR   RO
 *  0x058 ERR_WHERE   RO  [7:0] warp, [15:8] núcleo
 *  0x080.. contadores de desempenho (RO), ver perf_*
 */
module krypton_regs #(
    parameter int NC = 4,
    parameter int NW = 8,
    parameter int NT = 8,
    parameter int NB = 4,
    parameter int NPERF = 16
)(
    input  wire          clk,
    input  wire          rst_n,

    input  wire  [11:0]  s_axil_awaddr,
    input  wire          s_axil_awvalid,
    output logic         s_axil_awready,
    input  wire  [31:0]  s_axil_wdata,
    input  wire  [3:0]   s_axil_wstrb,
    input  wire          s_axil_wvalid,
    output logic         s_axil_wready,
    output logic [1:0]   s_axil_bresp,
    output logic         s_axil_bvalid,
    input  wire          s_axil_bready,
    input  wire  [11:0]  s_axil_araddr,
    input  wire          s_axil_arvalid,
    output logic         s_axil_arready,
    output logic [31:0]  s_axil_rdata,
    output logic [1:0]   s_axil_rresp,
    output logic         s_axil_rvalid,
    input  wire          s_axil_rready,

    output logic         soft_reset,
    output logic [31:0]  rb_base, rb_size, rb_wptr,
    input  wire  [31:0]  rb_rptr,
    output logic         rb_reset,
    output logic [31:0]  local_base,
    output logic [4:0]   stack_log2,
    output logic [63:0]  mem_base,
    output logic         mmu_enable,
    output logic         mmu_flush,
    output logic [63:0]  mmu_root,
    input  wire          busy,
    input  wire          err_instr_v,
    input  wire  [31:0]  err_pc, err_instr, err_where,
    output logic         err_clear,
    input  wire          mmu_fault,
    input  wire  [31:0]  mmu_fault_va,
    input  wire  [3:0]   mmu_fault_cause,
    input  wire          axi_error,
    input  wire          cmd_err,
    input  wire          fence_irq,
    input  wire  [31:0]  fence_value,
    input  wire  [31:0]  perf [NPERF],
    output logic         irq
);
    logic [2:0] irq_st, irq_en;
    logic       err_seen, flt_seen;

    // ---------------- escrita ----------------
    logic        aw_v, w_v;
    logic [11:0] aw_a;
    logic [31:0] w_d;
    assign s_axil_awready = !aw_v && !s_axil_bvalid;
    assign s_axil_wready  = !w_v && !s_axil_bvalid;
    assign s_axil_bresp   = 2'b00;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_v <= 1'b0; w_v <= 1'b0; s_axil_bvalid <= 1'b0;
            soft_reset <= 1'b0; rb_base <= '0; rb_size <= 32'd4096; rb_wptr <= '0; rb_reset <= 1'b0;
            local_base <= 32'hC000_0000; stack_log2 <= 5'd10; mem_base <= '0;
            mmu_enable <= 1'b0; mmu_flush <= 1'b0; mmu_root <= '0;
            irq_st <= '0; irq_en <= '0; err_clear <= 1'b0; err_seen <= 1'b0; flt_seen <= 1'b0;
        end else begin
            soft_reset <= 1'b0; rb_reset <= 1'b0; mmu_flush <= 1'b0; err_clear <= 1'b0;
            if (s_axil_awvalid && s_axil_awready) begin aw_v <= 1'b1; aw_a <= s_axil_awaddr; end
            if (s_axil_wvalid && s_axil_wready) begin w_v <= 1'b1; w_d <= s_axil_wdata; end
            if (s_axil_bvalid && s_axil_bready) s_axil_bvalid <= 1'b0;
            if (aw_v && w_v) begin
                aw_v <= 1'b0; w_v <= 1'b0; s_axil_bvalid <= 1'b1;
                case (aw_a[11:2])
                    10'h003: begin
                        if (w_d[0]) begin soft_reset <= 1'b1; rb_reset <= 1'b1; rb_wptr <= '0; end
                        if (w_d[1]) err_clear <= 1'b1;
                    end
                    10'h004: rb_base <= w_d;
                    10'h005: rb_size <= w_d;
                    10'h006: rb_wptr <= w_d;
                    10'h008: irq_st <= irq_st & ~w_d[2:0];
                    10'h009: irq_en <= w_d[2:0];
                    10'h00B: local_base <= w_d;
                    10'h00C: stack_log2 <= w_d[4:0];
                    10'h00D: mem_base[31:0] <= w_d;
                    10'h00E: mem_base[63:32] <= w_d;
                    10'h00F: begin mmu_enable <= w_d[0]; mmu_flush <= 1'b1; end
                    10'h010: mmu_root[31:0] <= w_d;
                    10'h011: mmu_root[63:32] <= w_d;
                    default: ;
                endcase
            end
            // interrupções (borda de subida)
            if (fence_irq) irq_st[0] <= 1'b1;
            err_seen <= err_instr_v | axi_error | cmd_err;
            if ((err_instr_v | axi_error | cmd_err) && !err_seen) irq_st[1] <= 1'b1;
            flt_seen <= mmu_fault;
            if (mmu_fault && !flt_seen) irq_st[2] <= 1'b1;
        end
    end
    assign irq = |(irq_st & irq_en);

    // ---------------- leitura ----------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_axil_rvalid <= 1'b0; s_axil_rdata <= '0;
        end else begin
            if (s_axil_rvalid && s_axil_rready) s_axil_rvalid <= 1'b0;
            if (s_axil_arvalid && s_axil_arready) begin
                s_axil_rvalid <= 1'b1;
                case (s_axil_araddr[11:2])
                    10'h000: s_axil_rdata <= 32'h4B52_5931;
                    10'h001: s_axil_rdata <= {8'(NB), 8'(NT), 8'(NW), 8'(NC)};
                    10'h002: s_axil_rdata <= {27'b0, cmd_err, axi_error, mmu_fault, err_instr_v, busy};
                    10'h004: s_axil_rdata <= rb_base;
                    10'h005: s_axil_rdata <= rb_size;
                    10'h006: s_axil_rdata <= rb_wptr;
                    10'h007: s_axil_rdata <= rb_rptr;
                    10'h008: s_axil_rdata <= {29'b0, irq_st};
                    10'h009: s_axil_rdata <= {29'b0, irq_en};
                    10'h00A: s_axil_rdata <= fence_value;
                    10'h00B: s_axil_rdata <= local_base;
                    10'h00C: s_axil_rdata <= {27'b0, stack_log2};
                    10'h00D: s_axil_rdata <= mem_base[31:0];
                    10'h00E: s_axil_rdata <= mem_base[63:32];
                    10'h00F: s_axil_rdata <= {31'b0, mmu_enable};
                    10'h010: s_axil_rdata <= mmu_root[31:0];
                    10'h011: s_axil_rdata <= mmu_root[63:32];
                    10'h012: s_axil_rdata <= mmu_fault_va;
                    10'h013: s_axil_rdata <= {28'b0, mmu_fault_cause};
                    10'h014: s_axil_rdata <= err_pc;
                    10'h015: s_axil_rdata <= err_instr;
                    10'h016: s_axil_rdata <= err_where;
                    default: begin
                        if (s_axil_araddr[11:2] >= 10'h020 && s_axil_araddr[11:2] < 10'(10'h020 + NPERF))
                            s_axil_rdata <= perf[s_axil_araddr[11:2] - 10'h020];
                        else s_axil_rdata <= '0;
                    end
                endcase
            end
        end
    end
    assign s_axil_arready = !s_axil_rvalid;
    assign s_axil_rresp   = 2'b00;

endmodule
