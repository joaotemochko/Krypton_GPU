`timescale 1ns/1ps
`default_nettype none

// Alchemist RV SoC (núcleo de simulação): cluster RV64 (Nebula ou Supernova) + GPU Krypton.
// Os dois clusters têm as mesmas portas AXI4; a macro KR_CPU_SUPERNOVA escolhe o Supernova.
// O interconnect (RAM, MMIO da GPU, UART, CLINT) é modelado no testbench C++.
// Arquivo gerado a partir das portas de nebula_axi_top e krypton_gpu.
`ifdef KR_CPU_SUPERNOVA
    `define KR_CPU_PKG supernova_pkg
    `define KR_CPU_TOP supernova_axi_top
`else
    `define KR_CPU_PKG nebula_pkg
    `define KR_CPU_TOP nebula_axi_top
`endif
module alchemist_soc_top
    import `KR_CPU_PKG::*;
#(
    parameter int NCPU          = 1,
    parameter int GPU_NC        = 2,
    parameter int GPU_NW        = 4,
    parameter int GPU_NT        = 8,
    parameter int GPU_AXI_DW    = 128,
    parameter int GPU_AXI_ID_W  = 8,
    parameter logic [PMA_N-1:0][55:0] PMA_BASE = '0,
    parameter logic [PMA_N-1:0][55:0] PMA_SIZE = '0,
    parameter logic [PMA_N-1:0][2:0]  PMA_ATTR = '0
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire  [63:0]           i_reset_vector,
    input  wire  [NCPU-1:0]  i_timer_irq,
    input  wire  [NCPU-1:0]  i_software_irq,
    input  wire  [NCPU-1:0]  i_external_irq,
    input  wire  [NCPU-1:0]  i_s_external_irq,
    output wire  [3:0]   o_m_axi_awid,
    output wire  [63:0]  o_m_axi_awaddr,
    output wire  [7:0]   o_m_axi_awlen,
    output wire  [2:0]   o_m_axi_awsize,
    output wire  [1:0]   o_m_axi_awburst,
    output wire         o_m_axi_awlock,
    output wire  [3:0]   o_m_axi_awcache,
    output wire  [2:0]   o_m_axi_awprot,
    output wire  [3:0]   o_m_axi_awqos,
    output wire         o_m_axi_awvalid,
    input  wire         i_m_axi_awready,
    output wire  [63:0]  o_m_axi_wdata,
    output wire  [7:0]   o_m_axi_wstrb,
    output wire         o_m_axi_wlast,
    output wire         o_m_axi_wvalid,
    input  wire         i_m_axi_wready,
    input  wire  [3:0]   i_m_axi_bid,
    input  wire  [1:0]   i_m_axi_bresp,
    input  wire         i_m_axi_bvalid,
    output wire         o_m_axi_bready,
    output wire  [3:0]   o_m_axi_arid,
    output wire  [63:0]  o_m_axi_araddr,
    output wire  [7:0]   o_m_axi_arlen,
    output wire  [2:0]   o_m_axi_arsize,
    output wire  [1:0]   o_m_axi_arburst,
    output wire         o_m_axi_arlock,
    output wire  [3:0]   o_m_axi_arcache,
    output wire  [2:0]   o_m_axi_arprot,
    output wire  [3:0]   o_m_axi_arqos,
    output wire         o_m_axi_arvalid,
    input  wire         i_m_axi_arready,
    input  wire  [3:0]   i_m_axi_rid,
    input  wire  [63:0]  i_m_axi_rdata,
    input  wire  [1:0]   i_m_axi_rresp,
    input  wire         i_m_axi_rlast,
    input  wire         i_m_axi_rvalid,
    output wire         o_m_axi_rready,
    input  wire  [11:0]          s_axil_awaddr,
    input  wire                  s_axil_awvalid,
    output logic                 s_axil_awready,
    input  wire  [31:0]          s_axil_wdata,
    input  wire  [3:0]           s_axil_wstrb,
    input  wire                  s_axil_wvalid,
    output logic                 s_axil_wready,
    output logic [1:0]           s_axil_bresp,
    output logic                 s_axil_bvalid,
    input  wire                  s_axil_bready,
    input  wire  [11:0]          s_axil_araddr,
    input  wire                  s_axil_arvalid,
    output logic                 s_axil_arready,
    output logic [31:0]          s_axil_rdata,
    output logic [1:0]           s_axil_rresp,
    output logic                 s_axil_rvalid,
    input  wire                  s_axil_rready,
    output logic [GPU_AXI_ID_W-1:0]  m_axi_awid,
    output logic [63:0]          m_axi_awaddr,
    output logic [7:0]           m_axi_awlen,
    output logic [2:0]           m_axi_awsize,
    output logic [1:0]           m_axi_awburst,
    output logic                 m_axi_awlock,
    output logic [3:0]           m_axi_awcache,
    output logic [2:0]           m_axi_awprot,
    output logic [3:0]           m_axi_awqos,
    output logic                 m_axi_awvalid,
    input  wire                  m_axi_awready,
    output logic [GPU_AXI_DW-1:0]    m_axi_wdata,
    output logic [GPU_AXI_DW/8-1:0]  m_axi_wstrb,
    output logic                 m_axi_wlast,
    output logic                 m_axi_wvalid,
    input  wire                  m_axi_wready,
    input  wire  [GPU_AXI_ID_W-1:0]  m_axi_bid,
    input  wire  [1:0]           m_axi_bresp,
    input  wire                  m_axi_bvalid,
    output logic                 m_axi_bready,
    output logic [GPU_AXI_ID_W-1:0]  m_axi_arid,
    output logic [63:0]          m_axi_araddr,
    output logic [7:0]           m_axi_arlen,
    output logic [2:0]           m_axi_arsize,
    output logic [1:0]           m_axi_arburst,
    output logic                 m_axi_arlock,
    output logic [3:0]           m_axi_arcache,
    output logic [2:0]           m_axi_arprot,
    output logic [3:0]           m_axi_arqos,
    output logic                 m_axi_arvalid,
    input  wire                  m_axi_arready,
    input  wire  [GPU_AXI_ID_W-1:0]  m_axi_rid,
    input  wire  [GPU_AXI_DW-1:0]    m_axi_rdata,
    input  wire  [1:0]           m_axi_rresp,
    input  wire                  m_axi_rlast,
    input  wire                  m_axi_rvalid,
    output logic                 m_axi_rready,
    output logic                 irq
);
    `KR_CPU_TOP #(.NUM_CORES(NCPU), .TIMER_DIV(100), .PMA_BASE(PMA_BASE), .PMA_SIZE(PMA_SIZE),
                     .PMA_ATTR(PMA_ATTR)) u_cpu (.*);
    krypton_gpu #(.NC(GPU_NC), .NW(GPU_NW), .NT(GPU_NT), .AXI_DW(GPU_AXI_DW),
                  .AXI_ID_W(GPU_AXI_ID_W)) u_gpu (.*);
`ifndef SYNTHESIS
    // depuração: +cputrace imprime as instruções efetivadas pela CPU
    logic [63:0] dbg_cyc;
    always_ff @(posedge clk) begin
        dbg_cyc <= dbg_cyc + 1;
        if ($test$plusargs("cputrace") && 1) begin
            for (int i = 0; i < $bits(u_cpu.u_cluster.g_core[0].u_core.trace_valid); i++)
                if (u_cpu.u_cluster.g_core[0].u_core.trace_valid[i])
                    $display("[%0d] CPU pc=%h instr=%h rd=%b%b:%0d %h", dbg_cyc, u_cpu.u_cluster.g_core[0].u_core.trace_pc[i],
                             u_cpu.u_cluster.g_core[0].u_core.trace_instr[i], u_cpu.u_cluster.g_core[0].u_core.trace_rd_en[i],
                             u_cpu.u_cluster.g_core[0].u_core.trace_rd_fp[i], u_cpu.u_cluster.g_core[0].u_core.trace_rd[i],
                             u_cpu.u_cluster.g_core[0].u_core.trace_rd_val[i]);
            if (u_cpu.u_cluster.g_core[0].u_core.trace_trap)
                $display("[%0d] CPU TRAP causa=%0d epc=%h", dbg_cyc, u_cpu.u_cluster.g_core[0].u_core.trace_trap_cause,
                         u_cpu.u_cluster.g_core[0].u_core.trace_trap_epc);
        end
    end
`endif
endmodule
