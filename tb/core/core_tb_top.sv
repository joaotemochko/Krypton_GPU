`timescale 1ns/1ps
`default_nettype none

// Núcleo Krypton isolado com as portas de memória achatadas para o testbench C++.
module core_tb_top
    import krypton_pkg::*;
#(
    parameter int NW = 4,
    parameter int NT = 8
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire  [31:0]          cfg_local_base,
    input  wire  [4:0]           cfg_stack_log2,
    input  wire                  inval_req,
    input  wire                  launch_valid,
    input  wire  [$clog2(NW)-1:0] launch_wid,
    input  wire  [31:0]          launch_pc,
    input  wire  [NT-1:0]        launch_mask,
    input  wire  [31:0]          launch_args,
    input  wire  [31:0]          launch_group,
    input  wire  [31:0]          launch_gbase,
    input  wire  [31:0]          launch_lbase,
    input  wire  [31:0]          launch_gsize,
    input  wire  [$clog2(NW)-1:0] launch_bar_id,
    input  wire  [$clog2(NW):0]  launch_bar_cnt,
    output logic [NW-1:0]        warp_busy,
    output logic                 idle,
    // porta de memória i (0 = I$, 1 = D$)
    output logic [1:0]           m_valid,
    input  wire  [1:0]           m_ready,
    output logic [1:0]           m_we,
    output logic [1:0]           m_amo,
    output logic [7:0]           m_amo_op,
    output logic [63:0]          m_addr,
    output logic [1023:0]        m_wdata,
    output logic [127:0]         m_wmask,
    output logic [23:0]          m_tag,
    input  wire  [1:0]           r_valid,
    input  wire  [1023:0]        r_data,
    input  wire  [23:0]          r_tag,
    output logic                 err_valid,
    output logic [31:0]          err_pc,
    output logic [31:0]          err_instr,
    output logic [31:0]          perf_instrs,
    output logic [31:0]          perf_cycles
);
    mreq_t q [2];
    mrsp_t p [2];
    always_comb begin
        for (int i = 0; i < 2; i++) begin
            m_we[i] = q[i].we; m_amo[i] = q[i].amo; m_amo_op[i*4 +: 4] = q[i].amo_op;
            m_addr[i*32 +: 32] = q[i].addr; m_wdata[i*512 +: 512] = q[i].wdata;
            m_wmask[i*64 +: 64] = q[i].wmask; m_tag[i*12 +: 12] = q[i].tag;
            p[i].rdata = r_data[i*512 +: 512]; p[i].tag = r_tag[i*12 +: 12];
        end
    end

    krypton_core #(.CORE_ID(0), .NC(1), .NW(NW), .NT(NT)) u_core (
        .clk(clk), .rst_n(rst_n),
        .cfg_local_base(cfg_local_base), .cfg_stack_log2(cfg_stack_log2), .inval_req(inval_req), .inval_done(),
        .launch_valid(launch_valid), .launch_wid(launch_wid), .launch_pc(launch_pc),
        .launch_mask(launch_mask), .launch_args(launch_args), .launch_group(launch_group),
        .launch_gbase(launch_gbase), .launch_lbase(launch_lbase), .launch_gsize(launch_gsize),
        .launch_ngroups(32'd1), .launch_bar_id(launch_bar_id), .launch_bar_cnt(launch_bar_cnt),
        .warp_busy(warp_busy), .idle(idle),
        .ic_mreq_valid(m_valid[0]), .ic_mreq_ready(m_ready[0]), .ic_mreq(q[0]),
        .ic_mrsp_valid(r_valid[0]), .ic_mrsp(p[0]),
        .dc_mreq_valid(m_valid[1]), .dc_mreq_ready(m_ready[1]), .dc_mreq(q[1]),
        .dc_mrsp_valid(r_valid[1]), .dc_mrsp(p[1]),
        .tex_req_valid(), .tex_req_ready(1'b0), .tex_req_w(), .tex_req_rd(), .tex_req_mask(),
        .tex_req_op(), .tex_req_u(), .tex_req_v(), .tex_req_desc(),
        .tex_rsp_valid(1'b0), .tex_rsp_ready(), .tex_rsp_w('0), .tex_rsp_rd('0),
        .tex_rsp_mask('0), .tex_rsp_data('0),
        .frag_req_valid(), .frag_req_w(), .frag_req_mask(), .frag_req_ready(1'b0), .frag_avail(1'b0), .frag_pos('0),
        .frag_l1('0), .frag_l2('0), .frag_z('0), .frag_tri('0),
        .rop_valid(), .rop_w(), .rop_pend('0), .rop_mask(), .rop_pos(), .rop_color(), .rop_depth(),
        
        .err_valid(err_valid), .err_pc(err_pc), .err_instr(err_instr), .err_w(), .err_clear(1'b0),
        .perf_instrs(perf_instrs), .perf_active_cycles(perf_cycles), .perf_ic_miss(), .perf_dc_miss()
    );
endmodule
