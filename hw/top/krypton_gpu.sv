`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_gpu
 * @brief GPU Krypton — topo para integração no Alchemist RV SoC.
 *
 *   - NC núcleos de shader (SM) RV32IMAF SIMT, cada um com NW warps x NT threads,
 *     I$, D$ write-through, memória compartilhada, TMU, rasterizador e ROP/tile buffer.
 *   - L2 compartilhado com NB bancos não-bloqueantes.
 *   - Frontend gráfico global (binner + alocador de tiles).
 *   - GMMU Sv39 + mestre AXI4 (endereço de 64 bits) para a memória do SoC.
 *   - Escravo AXI4-Lite para os registradores; uma linha de IRQ para o PLIC.
 */
module krypton_gpu
    import krypton_pkg::*;
#(
    parameter int NC         = 4,      // núcleos Krypton (1..8)
    parameter int NW         = 8,      // warps por núcleo
    parameter int NT         = 16,     // threads por warp
    parameter int NB         = 4,      // bancos do L2
    parameter int L2_BANK_KB = 64,
    parameter int L2_WAYS    = 8,
    parameter int L2_MSHR    = 8,
    parameter int ICACHE_KB  = 16,
    parameter int DCACHE_KB  = 16,
    parameter int TCACHE_KB  = 8,
    parameter int SMEM_KB    = 16,
    parameter int TILE       = 32,     // tile de renderização (pixels)
    parameter int AXI_DW     = 128,
    parameter int AXI_ID_W   = 8
)(
    input  wire                  clk,
    input  wire                  rst_n,

    // registradores (AXI4-Lite)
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

    // memória (AXI4 mestre)
    output logic [AXI_ID_W-1:0]  m_axi_awid,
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
    output logic [AXI_DW-1:0]    m_axi_wdata,
    output logic [AXI_DW/8-1:0]  m_axi_wstrb,
    output logic                 m_axi_wlast,
    output logic                 m_axi_wvalid,
    input  wire                  m_axi_wready,
    input  wire  [AXI_ID_W-1:0]  m_axi_bid,
    input  wire  [1:0]           m_axi_bresp,
    input  wire                  m_axi_bvalid,
    output logic                 m_axi_bready,
    output logic [AXI_ID_W-1:0]  m_axi_arid,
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
    input  wire  [AXI_ID_W-1:0]  m_axi_rid,
    input  wire  [AXI_DW-1:0]    m_axi_rdata,
    input  wire  [1:0]           m_axi_rresp,
    input  wire                  m_axi_rlast,
    input  wire                  m_axi_rvalid,
    output logic                 m_axi_rready,

    output logic                 irq
);
    localparam int WID_W  = $clog2(NW);
    localparam int NP     = NC + 1;          // portas do L2: SMs + frontend gráfico
    localparam int MID_W  = $clog2(L2_MSHR);
    localparam int NMC    = NB + 2;          // clientes AXI: bancos + CP + PTW
    localparam int NPERF  = 16;

    // =====================================================================
    // Reset por software (síncrono)
    // =====================================================================
    logic soft_reset;
    logic rst_soft_n;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) rst_soft_n <= 1'b0;
        else        rst_soft_n <= !soft_reset;
    end
    wire rstn = rst_n && rst_soft_n;

    // =====================================================================
    // Registradores
    // =====================================================================
    logic [31:0] rb_base, rb_size, rb_wptr, rb_rptr, local_base, fence_value;
    logic        rb_reset, mmu_enable, mmu_flush, cp_busy, fence_irq, err_clear;
    logic [4:0]  stack_log2;
    logic [63:0] mem_base, mmu_root;
    logic        mmu_fault, axi_error;
    logic [31:0] mmu_fault_va;
    logic [3:0]  mmu_fault_cause;
    logic [31:0] perf [NPERF];
    logic [NC-1:0]        c_err_v;
    logic [31:0]          c_err_pc [NC], c_err_instr [NC];
    logic [WID_W-1:0]     c_err_w  [NC];
    logic        err_v, cmd_err;
    logic [31:0] err_pc, err_instr, err_where;

    always_comb begin
        err_v = |c_err_v; err_pc = '0; err_instr = '0; err_where = '0;
        for (int c = NC - 1; c >= 0; c--)
            if (c_err_v[c]) begin
                err_pc = c_err_pc[c]; err_instr = c_err_instr[c];
                err_where = {16'b0, 8'(c), 8'(c_err_w[c])};
            end
    end

    krypton_regs #(.NC(NC), .NW(NW), .NT(NT), .NB(NB), .NPERF(NPERF)) u_regs (
        .clk(clk), .rst_n(rst_n),
        .s_axil_awaddr(s_axil_awaddr), .s_axil_awvalid(s_axil_awvalid), .s_axil_awready(s_axil_awready),
        .s_axil_wdata(s_axil_wdata), .s_axil_wstrb(s_axil_wstrb), .s_axil_wvalid(s_axil_wvalid),
        .s_axil_wready(s_axil_wready), .s_axil_bresp(s_axil_bresp), .s_axil_bvalid(s_axil_bvalid),
        .s_axil_bready(s_axil_bready), .s_axil_araddr(s_axil_araddr), .s_axil_arvalid(s_axil_arvalid),
        .s_axil_arready(s_axil_arready), .s_axil_rdata(s_axil_rdata), .s_axil_rresp(s_axil_rresp),
        .s_axil_rvalid(s_axil_rvalid), .s_axil_rready(s_axil_rready),
        .soft_reset(soft_reset), .rb_base(rb_base), .rb_size(rb_size), .rb_wptr(rb_wptr),
        .rb_rptr(rb_rptr), .rb_reset(rb_reset), .local_base(local_base), .stack_log2(stack_log2),
        .mem_base(mem_base), .mmu_enable(mmu_enable), .mmu_flush(mmu_flush), .mmu_root(mmu_root),
        .busy(cp_busy), .err_instr_v(err_v), .err_pc(err_pc), .err_instr(err_instr),
        .err_where(err_where), .err_clear(err_clear), .mmu_fault(mmu_fault),
        .mmu_fault_va(mmu_fault_va), .mmu_fault_cause(mmu_fault_cause), .axi_error(axi_error), .cmd_err(cmd_err),
        .fence_irq(fence_irq), .fence_value(fence_value), .perf(perf), .irq(irq)
    );

    // =====================================================================
    // Processador de comandos
    // =====================================================================
    logic                  cp_rd_valid, cp_rd_ready, cp_rsp_valid, cp_wr_valid, cp_wr_ready, cp_wr_ack;
    logic [31:0]           cp_rd_addr, cp_wr_addr;
    logic [511:0]          cp_wr_data, mc_rsp_data;
    logic [63:0]           cp_wr_strb;
    logic                  l2_flush, l2_inval, l2_flush_done, l2_busy, l1_inval;
    logic [NC-1:0]         l1_inval_done, core_idle;
    logic [NC-1:0][NW-1:0] warp_busy;
    logic [NC-1:0]         launch_valid;
    logic [WID_W-1:0]      launch_wid, launch_bar_id;
    logic [31:0]           launch_pc, launch_args, launch_group, launch_gbase, launch_lbase;
    logic [31:0]           launch_gsize, launch_ngroups;
    logic [NT-1:0]         launch_mask;
    logic [WID_W:0]        launch_bar_cnt;
    logic                  draw_start, draw_binned, gfx_idle;
    logic [31:0]           draw_args [7];
    logic [31:0]           perf_cmds;

    krypton_cp #(.NC(NC), .NW(NW), .NT(NT)) u_cp (
        .clk(clk), .rst_n(rstn),
        .rb_base(rb_base), .rb_size(rb_size), .rb_wptr(rb_wptr), .rb_rptr(rb_rptr),
        .rb_reset(rb_reset), .halt(err_v || mmu_fault || axi_error || cmd_err), .busy(cp_busy),
        .fence_irq(fence_irq), .fence_value(fence_value),
        .m_rd_valid(cp_rd_valid), .m_rd_ready(cp_rd_ready), .m_rd_addr(cp_rd_addr),
        .m_rsp_valid(cp_rsp_valid), .m_rsp_data(mc_rsp_data),
        .m_wr_valid(cp_wr_valid), .m_wr_ready(cp_wr_ready), .m_wr_addr(cp_wr_addr),
        .m_wr_data(cp_wr_data), .m_wr_strb(cp_wr_strb), .m_wr_ack(cp_wr_ack),
        .l2_flush(l2_flush), .l2_inval(l2_inval), .l2_flush_done(l2_flush_done), .l2_busy(l2_busy),
        .l1_inval(l1_inval), .l1_inval_done(l1_inval_done),
        .warp_busy(warp_busy), .core_idle(core_idle),
        .launch_valid(launch_valid), .launch_wid(launch_wid), .launch_pc(launch_pc),
        .launch_mask(launch_mask), .launch_args(launch_args), .launch_group(launch_group),
        .launch_gbase(launch_gbase), .launch_lbase(launch_lbase), .launch_gsize(launch_gsize),
        .launch_ngroups(launch_ngroups), .launch_bar_id(launch_bar_id), .launch_bar_cnt(launch_bar_cnt),
        .draw_start(draw_start), .draw_args(draw_args), .draw_binned(draw_binned),
        .draw_done(gfx_idle), .gfx_idle(gfx_idle), .perf_cmds(perf_cmds), .cmd_err(cmd_err)
    );

    // =====================================================================
    // Frontend gráfico (binner + distribuição de tiles)
    // =====================================================================
    logic [NP-1:0]        l2_req_valid_v, l2_req_ready, l2_rsp_valid;
    mreq_t                l2_req [NP];
    mrsp_t                l2_rsp [NP];
    gfx_cfg_t             gcfg;
    logic [NC-1:0]        tile_req, tile_gnt;
    logic [15:0]          tile_id, tile_cnt, tile_x, tile_y;
    logic                 tile_none, gfx_overflow;
    logic [NC-1:0]        sm_gfx_idle;
    logic [31:0]          perf_tris, perf_bins;

    krypton_gfx #(.NC(NC), .TILE(TILE)) u_gfx (
        .clk(clk), .rst_n(rstn),
        .draw_start(draw_start), .draw_args(draw_args), .draw_binned(draw_binned),
        .gfx_idle(gfx_idle), .cfg(gcfg),
        .tile_req(tile_req), .tile_gnt(tile_gnt), .tile_id(tile_id), .tile_x(tile_x), .tile_y(tile_y), .tile_cnt(tile_cnt),
        .tile_none(tile_none), .sm_idle(sm_gfx_idle),
        .mreq_valid(l2_req_valid_v[NC]), .mreq_ready(l2_req_ready[NC]), .mreq(l2_req[NC]),
        .mrsp_valid(l2_rsp_valid[NC]), .mrsp(l2_rsp[NC]),
        .perf_tris(perf_tris), .perf_bins(perf_bins), .overflow(gfx_overflow)
    );

    // =====================================================================
    // Núcleos (SM)
    // =====================================================================
    logic [31:0] c_instrs [NC], c_active [NC], c_icm [NC], c_dcm [NC], c_pix [NC], c_quads [NC], c_tex [NC];

    for (genvar c = 0; c < NC; c++) begin : g_sm
        krypton_sm #(
            .CORE_ID(c), .NC(NC), .NW(NW), .NT(NT), .ICACHE_KB(ICACHE_KB), .DCACHE_KB(DCACHE_KB),
            .TCACHE_KB(TCACHE_KB), .SMEM_KB(SMEM_KB), .TILE(TILE)
        ) u_sm (
            .clk(clk), .rst_n(rstn),
            .cfg_local_base(local_base), .cfg_stack_log2(stack_log2),
            .inval_req(l1_inval), .inval_done(l1_inval_done[c]),
            .launch_valid(launch_valid[c]), .launch_wid(launch_wid), .launch_pc(launch_pc),
            .launch_mask(launch_mask), .launch_args(launch_args), .launch_group(launch_group),
            .launch_gbase(launch_gbase), .launch_lbase(launch_lbase), .launch_gsize(launch_gsize),
            .launch_ngroups(launch_ngroups), .launch_bar_id(launch_bar_id), .launch_bar_cnt(launch_bar_cnt),
            .warp_busy(warp_busy[c]), .idle(core_idle[c]),
            .gcfg(gcfg), .gfx_active(draw_binned), .tile_req(tile_req[c]), .tile_gnt(tile_gnt[c]),
            .tile_id(tile_id), .tile_x(tile_x), .tile_y(tile_y), .tile_cnt(tile_cnt), .tile_none(tile_none), .gfx_idle(sm_gfx_idle[c]),
            .mreq_valid(l2_req_valid_v[c]), .mreq_ready(l2_req_ready[c]), .mreq(l2_req[c]),
            .mrsp_valid(l2_rsp_valid[c]), .mrsp(l2_rsp[c]),
            .err_valid(c_err_v[c]), .err_pc(c_err_pc[c]), .err_instr(c_err_instr[c]), .err_w(c_err_w[c]),
            .err_clear(err_clear),
            .perf_instrs(c_instrs[c]), .perf_active_cycles(c_active[c]), .perf_ic_miss(c_icm[c]),
            .perf_dc_miss(c_dcm[c]), .perf_pixels(c_pix[c]), .perf_quads(c_quads[c]), .perf_tex(c_tex[c])
        );
    end

    // =====================================================================
    // L2
    // =====================================================================
    logic [NB-1:0]      mrd_valid, mrd_ready, mrd_rsp_valid, mrd_rsp_ready, mwr_valid, mwr_ready, mwr_ack;
    logic [31:0]        mrd_addr [NB], mwr_addr [NB];
    logic [MID_W-1:0]   mrd_id [NB], mrd_rsp_id [NB];
    logic [511:0]       mrd_rsp_data [NB], mwr_data [NB];
    logic [31:0]        l2_hits, l2_misses;

    krypton_l2 #(.NP(NP), .NB(NB), .BANK_KB(L2_BANK_KB), .WAYS(L2_WAYS), .NMSHR(L2_MSHR)) u_l2 (
        .clk(clk), .rst_n(rstn),
        .req_valid(l2_req_valid_v), .req_ready(l2_req_ready), .req(l2_req),
        .rsp_valid(l2_rsp_valid), .rsp(l2_rsp),
        .mrd_valid(mrd_valid), .mrd_ready(mrd_ready), .mrd_addr(mrd_addr), .mrd_id(mrd_id),
        .mrd_rsp_valid(mrd_rsp_valid), .mrd_rsp_ready(mrd_rsp_ready), .mrd_rsp_id(mrd_rsp_id),
        .mrd_rsp_data(mrd_rsp_data), .mwr_valid(mwr_valid), .mwr_ready(mwr_ready),
        .mwr_addr(mwr_addr), .mwr_data(mwr_data), .mwr_ack(mwr_ack),
        .flush_req(l2_flush), .flush_inval(l2_inval), .flush_done(l2_flush_done), .busy(l2_busy),
        .perf_hits(l2_hits), .perf_misses(l2_misses)
    );

    // =====================================================================
    // Controlador de memória AXI + GMMU
    // =====================================================================
    logic [NMC-1:0]  mc_rd_valid, mc_rd_ready, mc_rd_phys, mc_rsp_valid, mc_rsp_ready;
    logic [NMC-1:0]  mc_wr_valid, mc_wr_ready, mc_wr_ack;
    logic [31:0]     mc_rd_addr [NMC], mc_wr_addr [NMC];
    logic [MID_W-1:0] mc_rd_id [NMC];
    logic [MID_W-1:0] mc_rsp_id;
    logic            mc_rsp_err;
    logic [511:0]    mc_wr_data [NMC];
    logic [63:0]     mc_wr_strb [NMC];
    logic [31:0]     x_va;
    logic            x_req, x_write, x_ok;
    logic [63:0]     x_pa;
    logic            pte_rd_valid, pte_rd_ready;
    logic [31:0]     pte_rd_addr, perf_tlb_miss;

    always_comb begin
        for (int b = 0; b < NB; b++) begin
            mc_rd_valid[b] = mrd_valid[b]; mrd_ready[b] = mc_rd_ready[b];
            mc_rd_addr[b]  = mrd_addr[b];  mc_rd_id[b] = mrd_id[b]; mc_rd_phys[b] = 1'b0;
            mrd_rsp_valid[b] = mc_rsp_valid[b]; mc_rsp_ready[b] = mrd_rsp_ready[b];
            mrd_rsp_id[b] = mc_rsp_id; mrd_rsp_data[b] = mc_rsp_data;
            mc_wr_valid[b] = mwr_valid[b]; mwr_ready[b] = mc_wr_ready[b];
            mc_wr_addr[b]  = mwr_addr[b];  mc_wr_data[b] = mwr_data[b]; mc_wr_strb[b] = '1;
            mwr_ack[b] = mc_wr_ack[b];
        end
        // CP
        mc_rd_valid[NB] = cp_rd_valid; cp_rd_ready = mc_rd_ready[NB]; mc_rd_addr[NB] = cp_rd_addr;
        mc_rd_id[NB] = '0; mc_rd_phys[NB] = 1'b0;
        cp_rsp_valid = mc_rsp_valid[NB]; mc_rsp_ready[NB] = 1'b1;
        mc_wr_valid[NB] = cp_wr_valid; cp_wr_ready = mc_wr_ready[NB]; mc_wr_addr[NB] = cp_wr_addr;
        mc_wr_data[NB] = cp_wr_data; mc_wr_strb[NB] = cp_wr_strb; cp_wr_ack = mc_wr_ack[NB];
        // PTW
        mc_rd_valid[NB+1] = pte_rd_valid; pte_rd_ready = mc_rd_ready[NB+1]; mc_rd_addr[NB+1] = pte_rd_addr;
        mc_rd_id[NB+1] = '0; mc_rd_phys[NB+1] = 1'b1;
        mc_rsp_ready[NB+1] = 1'b1;
        mc_wr_valid[NB+1] = 1'b0; mc_wr_addr[NB+1] = '0; mc_wr_data[NB+1] = '0; mc_wr_strb[NB+1] = '0;
    end

    krypton_gmmu u_gmmu (
        .clk(clk), .rst_n(rstn),
        .cfg_enable(mmu_enable), .cfg_root(mmu_root), .cfg_mem_base(mem_base), .cfg_flush(mmu_flush),
        .xlat_req(x_req), .xlat_va(x_va), .xlat_write(x_write), .xlat_ok(x_ok), .xlat_pa(x_pa),
        .pte_rd_valid(pte_rd_valid), .pte_rd_ready(pte_rd_ready), .pte_rd_addr(pte_rd_addr),
        .pte_rsp_valid(mc_rsp_valid[NB+1]), .pte_rsp_data(mc_rsp_data),
        .fault(mmu_fault), .fault_va(mmu_fault_va), .fault_cause(mmu_fault_cause),
        .perf_tlb_miss(perf_tlb_miss)
    );

    krypton_axi_mem #(.NC(NMC), .IDW(MID_W), .DW(AXI_DW), .AXI_ID_W(AXI_ID_W)) u_mc (
        .clk(clk), .rst_n(rstn),
        .rd_valid(mc_rd_valid), .rd_ready(mc_rd_ready), .rd_addr(mc_rd_addr), .rd_id(mc_rd_id),
        .rd_phys(mc_rd_phys), .rsp_valid(mc_rsp_valid), .rsp_ready(mc_rsp_ready), .rsp_id(mc_rsp_id),
        .rsp_data(mc_rsp_data), .rsp_err(mc_rsp_err),
        .wr_valid(mc_wr_valid), .wr_ready(mc_wr_ready), .wr_addr(mc_wr_addr), .wr_data(mc_wr_data),
        .wr_strb(mc_wr_strb), .wr_ack(mc_wr_ack),
        .xlat_va(x_va), .xlat_req(x_req), .xlat_write(x_write), .xlat_ok(x_ok), .xlat_pa(x_pa),
        .phys_base(mem_base),
        .m_axi_awid(m_axi_awid), .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen),
        .m_axi_awsize(m_axi_awsize), .m_axi_awburst(m_axi_awburst), .m_axi_awlock(m_axi_awlock),
        .m_axi_awcache(m_axi_awcache), .m_axi_awprot(m_axi_awprot), .m_axi_awqos(m_axi_awqos),
        .m_axi_awvalid(m_axi_awvalid), .m_axi_awready(m_axi_awready),
        .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wlast(m_axi_wlast),
        .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bid(m_axi_bid), .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid),
        .m_axi_bready(m_axi_bready),
        .m_axi_arid(m_axi_arid), .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst), .m_axi_arlock(m_axi_arlock),
        .m_axi_arcache(m_axi_arcache), .m_axi_arprot(m_axi_arprot), .m_axi_arqos(m_axi_arqos),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rid(m_axi_rid), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rlast(m_axi_rlast), .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready),
        .axi_error(axi_error)
    );

    // =====================================================================
    // Contadores de desempenho
    // =====================================================================
    logic [63:0] cyc;
    logic [31:0] busy_cyc;
    always_ff @(posedge clk or negedge rstn) begin
        if (!rstn) begin cyc <= '0; busy_cyc <= '0; end
        else begin
            cyc <= cyc + 1;
            if (cp_busy) busy_cyc <= busy_cyc + 1;
        end
    end
    always_comb begin
        logic [31:0] si, sa, sic, sdc, sp, sq, st;
        si = '0; sa = '0; sic = '0; sdc = '0; sp = '0; sq = '0; st = '0;
        for (int c = 0; c < NC; c++) begin
            si += c_instrs[c]; sa += c_active[c]; sic += c_icm[c]; sdc += c_dcm[c];
            sp += c_pix[c]; sq += c_quads[c]; st += c_tex[c];
        end
        perf[0]  = cyc[31:0];   perf[1]  = cyc[63:32];  perf[2]  = busy_cyc;  perf[3]  = si;
        perf[4]  = sa;          perf[5]  = sic;         perf[6]  = sdc;       perf[7]  = l2_hits;
        perf[8]  = l2_misses;   perf[9]  = perf_tlb_miss; perf[10] = perf_cmds; perf[11] = perf_tris;
        perf[12] = perf_bins;   perf[13] = sq;          perf[14] = sp;        perf[15] = st;
    end

endmodule
