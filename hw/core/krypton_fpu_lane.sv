`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_fpu_lane
 * @brief Uma lane da FPU: FMA fundido, conversões, comparações, min/max, classe
 *        e conversões de cor (KR.PK8/KR.PK8H/KR.UP8). Latência fixa de 5 ciclos.
 *
 *  O caminho FMA e o caminho "misc" recebem os operandos só quando a operação é
 *  deles (isolamento de operandos).
 */
module krypton_fpu_lane
    import krypton_pkg::*;
    import krypton_fp_pkg::*;
(
    input  wire         clk,
    input  wire         rst_n,
    input  wire         adv,
    input  wire         in_valid,
    input  wire  [4:0]  op,
    input  wire  [2:0]  rm,
    input  wire  [31:0] a,
    input  wire  [31:0] b,
    input  wire  [31:0] c,
    output logic [31:0] res,
    output logic [4:0]  flags
);
    // ---------------- caminho FMA ----------------
    logic        is_fma, is_int, is_mul, ineg;
    logic [31:0] fa, fb, fc;
    always_comb begin
        is_fma = 1'b1; is_int = 1'b0; is_mul = 1'b0; ineg = 1'b0;
        fa = a; fb = b; fc = c;
        case (op)
            FP_ADD:    begin fb = FP_ONE; fc = b; end
            FP_SUB:    begin fb = FP_ONE; fc = {~b[31], b[30:0]}; end
            FP_MUL:    is_mul = 1'b1;
            FP_MADD:   ;
            FP_MSUB:   fc = {~c[31], c[30:0]};
            FP_NMSUB:  fa = {~a[31], a[30:0]};
            FP_NMADD:  begin fa = {~a[31], a[30:0]}; fc = {~c[31], c[30:0]}; end
            FP_CVTSW:  begin is_int = 1'b1; ineg = a[31]; fa = a[31] ? -a : a; fb = '0; end
            FP_CVTSWU: begin is_int = 1'b1; fb = '0; end
            default:   is_fma = 1'b0;
        endcase
        if (!(in_valid && is_fma)) begin fa = '0; fb = '0; fc = '0; end
    end
    logic        f_v;
    logic [31:0] f_res;
    logic [4:0]  f_flg;
    krypton_fma_pipe u_fma (
        .clk(clk), .rst_n(rst_n), .adv(adv), .in_valid(in_valid && is_fma), .is_int(is_int), .int_neg(ineg),
        .is_mul(is_mul), .a(fa), .b(fb), .c(fc), .rm(rm), .out_valid(f_v), .res(f_res), .flags(f_flg)
    );

    // ---------------- caminho misc ----------------
    wire         mv0 = in_valid && !is_fma;
    logic [4:1]  mv;
    logic [31:0] m1_r, m2_r, m3_r, m4_r, m5_r;
    logic [4:0]  m1_f, m2_f, m3_f, m4_f, m5_f;
    // conversão float -> int: E1 desloca, E2 arredonda e satura
    logic        ci1, ci_sg, ci_s, ci_g, ci_t, ci_big, ci_nan;
    logic [2:0]  ci_rm;
    logic [32:0] ci_iv;

    logic [31:0] mc_r;
    logic [4:0]  mc_f;
    always_comb begin
        logic snan, qn;
        snan = fp_is_snan(a) || fp_is_snan(b);
        qn   = fp_is_nan(a) || fp_is_nan(b);
        mc_r = a; mc_f = '0;
        case (op)
            FP_SGNJ:  mc_r = {b[31], a[30:0]};
            FP_SGNJN: mc_r = {~b[31], a[30:0]};
            FP_SGNJX: mc_r = {a[31] ^ b[31], a[30:0]};
            FP_MIN:   begin mc_r = fp_minmax(a, b, 1'b0); mc_f[4] = snan; end
            FP_MAX:   begin mc_r = fp_minmax(a, b, 1'b1); mc_f[4] = snan; end
            FP_EQ:    begin mc_r = {31'b0, fp_eq(a, b)};  mc_f[4] = snan; end
            FP_LT:    begin mc_r = {31'b0, fp_lt(a, b)};  mc_f[4] = qn; end
            FP_LE:    begin mc_r = {31'b0, fp_le(a, b)};  mc_f[4] = qn; end
            FP_CLASS: mc_r = {22'b0, fp_class(a)};
            FP_PK8:   mc_r = {16'b0, fp_to_unorm8(b), fp_to_unorm8(a)};
            FP_PK8H:  mc_r = {fp_to_unorm8(b), fp_to_unorm8(a), 16'b0};
            FP_UP8:   mc_r = fp_from_unorm8(a[{b[1:0], 3'b0} +: 8]);
            default:  mc_r = a;          // FMV.X.W / FMV.W.X
        endcase
    end

    logic [31:0] ci_r;
    logic [4:0]  ci_f;
    always_comb begin
        logic        inc, ov;
        logic [33:0] v;
        case (ci_rm)
            RM_RTZ:  inc = 1'b0;
            RM_RDN:  inc = ci_s & (ci_g | ci_t);
            RM_RUP:  inc = !ci_s & (ci_g | ci_t);
            RM_RMM:  inc = ci_g;
            default: inc = ci_g & (ci_t | ci_iv[0]);
        endcase
        v  = {1'b0, ci_iv} + {33'b0, inc};
        if (ci_sg) ov = ci_big || (ci_s ? (v > 34'h0_8000_0000) : (v > 34'h0_7FFF_FFFF));
        else       ov = ci_s ? (ci_big || v != 0) : (ci_big || v > 34'h0_FFFF_FFFF);
        ci_f = '0;
        if (ci_nan || ov) begin
            ci_f[4] = 1'b1;
            if (ci_sg) ci_r = (ci_s && !ci_nan) ? 32'h8000_0000 : 32'h7FFF_FFFF;
            else       ci_r = (ci_s && !ci_nan) ? 32'h0 : 32'hFFFF_FFFF;
        end else begin
            ci_r = ci_s ? -v[31:0] : v[31:0];
            ci_f[0] = ci_g | ci_t;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) mv <= '0;
        else if (adv) mv <= {mv[3:1], mv0};
    end
    always_ff @(posedge clk) if (adv) begin
        if (mv0) begin
            ci1 <= (op == FP_CVTWS) || (op == FP_CVTWUS);
            m1_r <= mc_r; m1_f <= mc_f;
            if (op == FP_CVTWS || op == FP_CVTWUS) begin
                logic signed [9:0] e;
                logic [57:0]       w;
                e = $signed({2'b0, a[30:23]}) - 10'sd127;      // |a| = 1.m * 2^e
                ci_sg <= (op == FP_CVTWS); ci_s <= a[31]; ci_rm <= rm;
                ci_nan <= fp_is_nan(a);
                ci_big <= (e >= 10'sd32);
                w = '0;
                if (e >= -10'sd1 && e < 10'sd32) w = {33'b0, a[30:23] != 0, a[22:0], 1'b0} << 6'(e + 10'sd1);
                // w = |a| * 2^25 (para e >= -1): parte inteira em [57:25]
                ci_iv <= w[57:25];
                ci_g  <= w[24];
                ci_t  <= (e < -10'sd1) ? (a[30:0] != 0) : (|w[23:0]);
            end
        end
        if (mv[1]) begin m2_r <= ci1 ? ci_r : m1_r; m2_f <= ci1 ? ci_f : m1_f; end
        if (mv[2]) begin m3_r <= m2_r; m3_f <= m2_f; end
        if (mv[3]) begin m4_r <= m3_r; m4_f <= m3_f; end
        if (mv[4]) begin m5_r <= m4_r; m5_f <= m4_f; end
    end

    assign res   = f_v ? f_res : m5_r;
    assign flags = f_v ? f_flg : m5_f;
endmodule
