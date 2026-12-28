`timescale 1ns/1ps
`default_nettype none

// Invólucro de teste das funções de krypton_fp_pkg e do krypton_fdivsqrt.
module fp_unit_top
    import krypton_fp_pkg::*;
(
    input  wire         clk,
    input  wire         rst_n,
    input  wire  [3:0]  op,
    input  wire  [2:0]  rm,
    input  wire  [31:0] a,
    input  wire  [31:0] b,
    input  wire  [31:0] c,
    output logic [31:0] res,
    // div/sqrt
    input  wire         ds_start,
    input  wire         ds_sqrt,
    output logic        ds_busy,
    output logic        ds_done,
    output logic [31:0] ds_res,
    output logic [4:0]  ds_flags,
    // lane em pipeline
    input  wire         l_valid,
    input  wire  [4:0]  l_op,
    output logic [31:0] l_res,
    output logic [4:0]  l_flags
);
    krypton_fpu_lane u_lane (
        .clk(clk), .rst_n(rst_n), .adv(1'b1), .in_valid(l_valid), .op(l_op), .rm(rm),
        .a(a), .b(b), .c(c), .res(l_res), .flags(l_flags)
    );
    always_comb begin
        case (op)
            4'd0:  res = fp_fma(a, b, c, rm);
            4'd1:  res = fp_add(a, b, rm);
            4'd2:  res = fp_mul(a, b, rm);
            4'd3:  res = fp_from_int(a, 1'b1, rm);
            4'd4:  res = fp_from_int(a, 1'b0, rm);
            4'd5:  res = fp_to_int(a, 1'b1, rm);
            4'd6:  res = fp_to_int(a, 1'b0, rm);
            4'd7:  res = {29'b0, fp_eq(a, b), fp_lt(a, b), fp_le(a, b)};
            4'd8:  res = fp_minmax(a, b, 1'b0);
            4'd9:  res = fp_minmax(a, b, 1'b1);
            4'd10: res = {22'b0, fp_class(a)};
            4'd11: res = fp_from_int64({b, a}, 1'b1, rm);
            default: res = '0;
        endcase
    end

    logic [0:0][31:0] ds_r;
    logic [0:0][4:0]  ds_f;
    assign ds_flags = ds_f[0];
    krypton_fdivsqrt #(.NT(1)) u_ds (
        .clk(clk), .rst_n(rst_n), .start(ds_start), .is_sqrt(ds_sqrt), .rm(rm),
        .a(a), .b(b), .busy(ds_busy), .done(ds_done), .result(ds_r), .flags(ds_f)
    );
    assign ds_res = ds_r[0];
endmodule
