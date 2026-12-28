`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_sm
 * @brief Um núcleo Krypton completo: núcleo SIMT + TMU + backend de pixels,
 *        com uma porta para o L2 (árbitro entre I$, D$, TMU e pixels).
 */
module krypton_sm
    import krypton_pkg::*;
#(
    parameter int CORE_ID   = 0,
    parameter int NC        = 1,
    parameter int NW        = 8,
    parameter int NT        = 8,
    parameter int ICACHE_KB = 16,
    parameter int DCACHE_KB = 16,
    parameter int TCACHE_KB = 8,
    parameter int SMEM_KB   = 16,
    parameter int TILE      = 32
)(
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire  [31:0]           cfg_local_base,
    input  wire  [4:0]            cfg_stack_log2,
    input  wire                   inval_req,
    output logic                  inval_done,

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

    input  gfx_cfg_t              gcfg,
    input  wire                   gfx_active,
    output logic                  tile_req,
    input  wire                   tile_gnt,
    input  wire  [15:0]           tile_id,
    input  wire  [15:0]           tile_x, tile_y,
    input  wire  [15:0]           tile_cnt,
    input  wire                   tile_none,
    output logic                  gfx_idle,

    output logic                  mreq_valid,
    input  wire                   mreq_ready,
    output mreq_t                 mreq,
    input  wire                   mrsp_valid,
    input  mrsp_t                 mrsp,

    output logic                  err_valid,
    output logic [31:0]           err_pc,
    output logic [31:0]           err_instr,
    output logic [$clog2(NW)-1:0] err_w,
    input  wire                   err_clear,

    output logic [31:0]           perf_instrs,
    output logic [31:0]           perf_active_cycles,
    output logic [31:0]           perf_ic_miss,
    output logic [31:0]           perf_dc_miss,
    output logic [31:0]           perf_pixels,
    output logic [31:0]           perf_quads,
    output logic [31:0]           perf_tex
);
    localparam int WID_W = $clog2(NW);

    // árbitro: 0 I$, 1 D$, 2 TMU, 3 pixels
    logic [3:0] a_valid, a_ready, a_rsp_valid;
    mreq_t      a_req [4];
    mrsp_t      a_rsp [4];

    krypton_mem_arb #(.N(4)) u_arb (
        .clk(clk), .rst_n(rst_n),
        .in_valid(a_valid), .in_ready(a_ready), .in_req(a_req),
        .in_rsp_valid(a_rsp_valid), .in_rsp(a_rsp),
        .out_valid(mreq_valid), .out_ready(mreq_ready), .out_req(mreq),
        .out_rsp_valid(mrsp_valid), .out_rsp(mrsp)
    );

    // núcleo <-> TMU
    logic                  tex_req_valid, tex_req_ready, tex_rsp_valid, tex_rsp_ready;
    logic [WID_W-1:0]      tex_req_w, tex_rsp_w;
    logic [5:0]            tex_req_rd, tex_rsp_rd;
    logic [NT-1:0]         tex_req_mask, tex_rsp_mask;
    logic [4:0]            tex_req_op;
    logic [NT-1:0][31:0]   tex_req_u, tex_req_v, tex_req_desc, tex_rsp_data;
    // núcleo <-> pixels
    logic                  frag_req_valid, frag_req_ready, frag_avail, rop_valid;
    logic [NW-1:0][NT-1:0] rop_pend;
    logic [WID_W-1:0]      frag_req_w, rop_w;
    logic [NT-1:0]         frag_req_mask, rop_mask;
    logic [NT-1:0][31:0]   frag_pos, frag_l1, frag_l2, frag_z, frag_tri, rop_pos, rop_color, rop_depth;
    logic                  core_idle, pix_idle, tmu_idle;

    krypton_core #(
        .CORE_ID(CORE_ID), .NC(NC), .NW(NW), .NT(NT),
        .ICACHE_KB(ICACHE_KB), .DCACHE_KB(DCACHE_KB), .SMEM_KB(SMEM_KB)
    ) u_core (
        .clk(clk), .rst_n(rst_n),
        .cfg_local_base(cfg_local_base), .cfg_stack_log2(cfg_stack_log2),
        .inval_req(inval_req), .inval_done(inval_done),
        .launch_valid(launch_valid), .launch_wid(launch_wid), .launch_pc(launch_pc),
        .launch_mask(launch_mask), .launch_args(launch_args), .launch_group(launch_group),
        .launch_gbase(launch_gbase), .launch_lbase(launch_lbase), .launch_gsize(launch_gsize),
        .launch_ngroups(launch_ngroups), .launch_bar_id(launch_bar_id), .launch_bar_cnt(launch_bar_cnt),
        .warp_busy(warp_busy), .idle(core_idle),
        .ic_mreq_valid(a_valid[0]), .ic_mreq_ready(a_ready[0]), .ic_mreq(a_req[0]),
        .ic_mrsp_valid(a_rsp_valid[0]), .ic_mrsp(a_rsp[0]),
        .dc_mreq_valid(a_valid[1]), .dc_mreq_ready(a_ready[1]), .dc_mreq(a_req[1]),
        .dc_mrsp_valid(a_rsp_valid[1]), .dc_mrsp(a_rsp[1]),
        .tex_req_valid(tex_req_valid), .tex_req_ready(tex_req_ready), .tex_req_w(tex_req_w),
        .tex_req_rd(tex_req_rd), .tex_req_mask(tex_req_mask), .tex_req_op(tex_req_op),
        .tex_req_u(tex_req_u), .tex_req_v(tex_req_v), .tex_req_desc(tex_req_desc),
        .tex_rsp_valid(tex_rsp_valid), .tex_rsp_ready(tex_rsp_ready), .tex_rsp_w(tex_rsp_w),
        .tex_rsp_rd(tex_rsp_rd), .tex_rsp_mask(tex_rsp_mask), .tex_rsp_data(tex_rsp_data),
        .frag_req_valid(frag_req_valid), .frag_req_w(frag_req_w), .frag_req_mask(frag_req_mask), .frag_req_ready(frag_req_ready), .frag_avail(frag_avail),
        .frag_pos(frag_pos), .frag_l1(frag_l1), .frag_l2(frag_l2), .frag_z(frag_z), .frag_tri(frag_tri),
        .rop_valid(rop_valid), .rop_w(rop_w), .rop_pend(rop_pend), .rop_mask(rop_mask), .rop_pos(rop_pos),
        .rop_color(rop_color), .rop_depth(rop_depth),
        .err_valid(err_valid), .err_pc(err_pc), .err_instr(err_instr), .err_w(err_w), .err_clear(err_clear),
        .perf_instrs(perf_instrs), .perf_active_cycles(perf_active_cycles),
        .perf_ic_miss(perf_ic_miss), .perf_dc_miss(perf_dc_miss)
    );

    krypton_tmu #(.NT(NT), .NW(NW), .SIZE_KB(TCACHE_KB)) u_tmu (
        .clk(clk), .rst_n(rst_n), .inval(inval_req),
        .req_valid(tex_req_valid), .req_ready(tex_req_ready), .req_w(tex_req_w), .req_rd(tex_req_rd),
        .req_mask(tex_req_mask), .req_op(tex_req_op), .req_u(tex_req_u), .req_v(tex_req_v),
        .req_desc(tex_req_desc),
        .rsp_valid(tex_rsp_valid), .rsp_ready(tex_rsp_ready), .rsp_w(tex_rsp_w), .rsp_rd(tex_rsp_rd),
        .rsp_mask(tex_rsp_mask), .rsp_data(tex_rsp_data),
        .mreq_valid(a_valid[2]), .mreq_ready(a_ready[2]), .mreq(a_req[2]),
        .mrsp_valid(a_rsp_valid[2]), .mrsp(a_rsp[2]),
        .perf_samples(perf_tex), .idle(tmu_idle)
    );

    krypton_pixel #(.NT(NT), .NW(NW), .TILE(TILE)) u_pix (
        .clk(clk), .rst_n(rst_n),
        .cfg(gcfg), .active(gfx_active),
        .tile_req(tile_req), .tile_gnt(tile_gnt), .tile_id(tile_id), .tile_x(tile_x), .tile_y(tile_y), .tile_cnt(tile_cnt),
        .tile_none(tile_none), .idle(pix_idle),
        .frag_req_valid(frag_req_valid), .frag_req_w(frag_req_w), .frag_req_mask(frag_req_mask), .frag_req_ready(frag_req_ready), .frag_avail(frag_avail),
        .frag_pos(frag_pos), .frag_l1(frag_l1), .frag_l2(frag_l2), .frag_z(frag_z), .frag_tri(frag_tri),
        .rop_valid(rop_valid), .rop_w(rop_w), .rop_pend(rop_pend), .rop_mask(rop_mask), .rop_pos(rop_pos),
        .rop_color(rop_color), .rop_depth(rop_depth),
        .mreq_valid(a_valid[3]), .mreq_ready(a_ready[3]), .mreq(a_req[3]),
        .mrsp_valid(a_rsp_valid[3]), .mrsp(a_rsp[3]),
        .perf_quads(perf_quads), .perf_pixels(perf_pixels)
    );

    assign idle     = core_idle && tmu_idle;
    assign gfx_idle = pix_idle;

endmodule
