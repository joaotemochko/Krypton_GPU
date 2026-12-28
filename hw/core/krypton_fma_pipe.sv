`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_fma_pipe
 * @brief FMA binary32 fundido (a*b + c) em 5 estágios, corretamente arredondado
 *        nos 5 modos RISC-V, com subnormais e flags IEEE 754.
 *
 *   E1  desempacota e multiplica (24x24)
 *   E2  alinha o operando menor (um único deslocador à direita com sticky)
 *   E3  soma/subtrai e toma o módulo
 *   E4  conta zeros à esquerda e normaliza (limitado para subnormais)
 *   E5  arredonda e empacota
 *
 *  Modo inteiro ('is_int'): converte o módulo de 64 bits {b,a} com sinal 'int_neg'
 *  usando os mesmos estágios de normalização e arredondamento.
 *  'is_mul': ignora c (o sinal do zero é sempre sa^sb).
 *  'adv' avança o pipeline inteiro; só estágios com dado válido trocam de valor,
 *  então as lanes inativas não consomem energia de chaveamento.
 */
module krypton_fma_pipe
    import krypton_fp_pkg::*;
(
    input  wire         clk,
    input  wire         rst_n,
    input  wire         adv,
    input  wire         in_valid,
    input  wire         is_int,
    input  wire         int_neg,
    input  wire         is_mul,
    input  wire  [31:0] a,
    input  wire  [31:0] b,
    input  wire  [31:0] c,
    input  wire  [2:0]  rm,
    output logic        out_valid,
    output logic [31:0] res,
    output logic [4:0]  flags      // {NV, DZ, OF, UF, NX}
);
    typedef logic signed [10:0] exp_t;

    logic v1, v2, v3, v4;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0; out_valid <= 1'b0; end
        else if (adv) begin v1 <= in_valid; v2 <= v1; v3 <= v2; v4 <= v3; out_valid <= v4; end
    end

    // =================== E1 ===================
    logic [23:0] ma, mb, mc;
    exp_t        ea, eb, ec;
    logic        sp, sc, sv, snv;
    logic [31:0] sval;
    always_comb begin
        ma = {a[30:23] != 0, a[22:0]}; ea = (a[30:23] == 0) ? -11'sd126 : exp_t'({3'b0, a[30:23]}) - 11'sd127;
        mb = {b[30:23] != 0, b[22:0]}; eb = (b[30:23] == 0) ? -11'sd126 : exp_t'({3'b0, b[30:23]}) - 11'sd127;
        mc = is_mul ? 24'd0 : {c[30:23] != 0, c[22:0]};
        ec = (is_mul || c[30:23] == 0) ? -11'sd126 : exp_t'({3'b0, c[30:23]}) - 11'sd127;
        sp = a[31] ^ b[31];
        sc = is_mul ? sp : c[31];
        sv = 1'b0; snv = 1'b0; sval = FP_QNAN;
        if (!is_int) begin
            snv = fp_is_snan(a) || fp_is_snan(b) || (!is_mul && fp_is_snan(c));
            if ((fp_is_inf(a) && fp_is_zero(b)) || (fp_is_inf(b) && fp_is_zero(a))) begin
                sv = 1'b1; snv = 1'b1;
            end else if (fp_is_nan(a) || fp_is_nan(b) || (!is_mul && fp_is_nan(c))) sv = 1'b1;
            else if (fp_is_inf(a) || fp_is_inf(b)) begin
                sv = 1'b1;
                if (!is_mul && fp_is_inf(c) && c[31] != sp) snv = 1'b1;
                else sval = {sp, 8'hFF, 23'b0};
            end else if (!is_mul && fp_is_inf(c)) begin sv = 1'b1; sval = c; end
        end
    end

    logic [47:0] p1;
    logic [23:0] mc1;
    exp_t        tp1, tc1;           // peso do bit mais alto de cada parcela
    logic        sp1, sc1, pz1, int1, sv1, snv1;
    logic [31:0] sval1;
    logic [2:0]  rm1;
    always_ff @(posedge clk) if (adv && in_valid) begin
        int1 <= is_int; rm1 <= rm; sv1 <= sv; snv1 <= snv; sval1 <= sval;
        if (is_int) begin
            {mc1, p1} <= {8'b0, b, a};
            sp1 <= int_neg; sc1 <= int_neg; pz1 <= 1'b0; tp1 <= '0; tc1 <= '0;
        end else begin
            p1  <= ma * mb;
            mc1 <= mc;
            tp1 <= ea + eb + 11'sd1;
            tc1 <= ec;
            sp1 <= sp; sc1 <= sc;
            pz1 <= (ma == 0) || (mb == 0);
        end
    end

    // =================== E2 ===================
    logic [93:0] big, sml_in, sml;
    logic        cdom, stk;
    exp_t        dsh, top;
    logic [6:0]  rsh;
    always_comb begin
        cdom   = pz1 || (tc1 >= tp1);
        dsh    = cdom ? tc1 - tp1 : tp1 - tc1;
        rsh    = (dsh > 11'sd95 || dsh < 0) ? 7'd95 : dsh[6:0];
        big    = cdom ? {mc1, 70'b0} : {p1, 46'b0};
        sml_in = cdom ? {pz1 ? 48'b0 : p1, 46'b0} : {mc1, 70'b0};
        top    = cdom ? tc1 : tp1;
        if (int1) begin
            big = {mc1[15:0], p1, 30'b0}; sml_in = '0; rsh = '0; top = 11'sd63; cdom = 1'b0;
        end
        sml = sml_in >> rsh;
        stk = |(sml_in & ~({94{1'b1}} << rsh));
        sml[0] = sml[0] | stk;
    end
    logic [93:0] big2, sml2;
    logic        sub2, sb2, zs2, sv2, snv2;
    exp_t        top2;
    logic [31:0] sval2;
    logic [2:0]  rm2;
    always_ff @(posedge clk) if (adv && v1) begin
        big2 <= big; sml2 <= sml; top2 <= top;
        sub2 <= sp1 ^ sc1;
        sb2  <= cdom ? sc1 : sp1;
        zs2  <= (sp1 == sc1) ? sp1 : (rm1 == RM_RDN);
        rm2  <= rm1; sv2 <= sv1; snv2 <= snv1; sval2 <= sval1;
    end

    // =================== E3 ===================
    // uma só soma dá as três respostas: A+B; A-B = A+~B+1; B-A = ~(A+~B)
    logic [95:0] s0, s1;
    assign {s1, s0} = add2_96({2'b0, big2}, sub2 ? ~{2'b0, sml2} : {2'b0, sml2});
    wire         neg3 = sub2 && s1[94];
    logic [94:0] mag3;
    logic        sg3, zs3, sv3, snv3;
    exp_t        top3, lim3;
    logic [31:0] sval3;
    logic [2:0]  rm3;
    always_ff @(posedge clk) if (adv && v2) begin
        mag3 <= !sub2 ? s0[94:0] : s1[94] ? ~s0[94:0] : s1[94:0];
        sg3  <= sb2 ^ neg3;
        lim3 <= top2 + 11'sd127;                        // deslocamento máximo sem passar de emin
        zs3  <= zs2; top3 <= top2; rm3 <= rm2; sv3 <= sv2; snv3 <= snv2; sval3 <= sval2;
    end

    // =================== E4 ===================
    logic [6:0]  lz, shl;
    logic [94:0] nrm;
    always_comb begin
        lz  = lzc128({mag3, 33'b0});
        shl = (exp_t'({4'b0, lz}) > lim3) ? lim3[6:0] : lz;
        nrm = mag3 << shl;
    end
    logic [23:0] m4;
    logic        g4, h4, s4, sg4, z4, sv4, snv4;
    exp_t        be4;
    logic [31:0] sval4;
    logic [2:0]  rm4;
    always_ff @(posedge clk) if (adv && v3) begin
        m4 <= nrm[94:71]; g4 <= nrm[70]; h4 <= nrm[69]; s4 <= |nrm[68:0];
        be4 <= nrm[94] ? top3 + 11'sd128 - exp_t'({4'b0, shl}) : 11'sd0;
        z4 <= (mag3 == 0);
        sg4 <= (mag3 == 0) ? zs3 : sg3;
        rm4 <= rm3; sv4 <= sv3; snv4 <= snv3; sval4 <= sval3;
    end

    // =================== E5 ===================
    function automatic logic rinc(input logic [2:0] m, input logic s, input logic l, input logic g, input logic t);
        case (m)
            RM_RTZ:  return 1'b0;
            RM_RDN:  return s & (g | t);
            RM_RUP:  return !s & (g | t);
            RM_RMM:  return g;
            default: return g & (t | l);
        endcase
    endfunction
    logic [31:0] r5;
    logic [4:0]  f5;
    always_comb begin
        logic        inc, nx, ovf, tiny;
        logic [31:0] r;
        inc = rinc(rm4, sg4, m4[0], g4, h4 | s4);
        nx  = g4 | h4 | s4;
        r   = {1'b0, be4[7:0], m4[22:0]} + {31'b0, inc};
        ovf = !z4 && ((be4 >= 11'sd255) || (r[30:23] == 8'hFF));
        // tininess após o arredondamento (regra RISC-V), com expoente ilimitado
        tiny = (be4 == 0) && !((&m4[22:0]) && g4 && rinc(rm4, sg4, 1'b1, h4, s4));
        f5 = '0;
        if (sv4) begin
            r5 = sval4; f5[4] = snv4;
        end else if (z4) r5 = {sg4, 31'b0};
        else if (ovf) begin
            r5 = {sg4, 8'hFF, 23'b0};
            if (rm4 == RM_RTZ || (rm4 == RM_RDN && !sg4) || (rm4 == RM_RUP && sg4)) r5 = {sg4, FP_MAXF[30:0]};
            f5 = 5'b00101;
        end else begin
            r5 = {sg4, r[30:0]};
            f5 = {3'b0, tiny & nx, nx};
        end
    end
    always_ff @(posedge clk) if (adv && v4) begin res <= r5; flags <= f5; end
endmodule
