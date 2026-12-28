`timescale 1ns/1ps
`default_nettype none

/**
 * @package krypton_fp_pkg
 * @brief Funções IEEE 754 binary32 (RV32F) usadas pelas lanes de FPU, pelo
 *        rasterizador e pela TMU.
 *
 *  - Todas as operações aritméticas são corretamente arredondadas nos 5 modos
 *    RISC-V (RNE, RTZ, RDN, RUP, RMM), com suporte completo a subnormais.
 *  - ADD/SUB/MUL são feitos pelo mesmo caminho FMA (a*1+c, a*b+(-0)), que é exato.
 *  - NaN de saída é sempre o NaN canônico RISC-V (0x7FC00000).
 *  - O caminho de execução dos shaders usa krypton_fma_pipe/krypton_fpu_lane (em
 *    pipeline, com fflags); fp_fma e derivadas são o modelo combinacional de
 *    referência e servem a cálculos multiciclo.
 */
package krypton_fp_pkg;

    localparam logic [31:0] FP_QNAN   = 32'h7FC0_0000;
    localparam logic [31:0] FP_ONE    = 32'h3F80_0000;
    localparam logic [31:0] FP_MAXF   = 32'h7F7F_FFFF;

    localparam logic [2:0] RM_RNE = 3'd0;
    localparam logic [2:0] RM_RTZ = 3'd1;
    localparam logic [2:0] RM_RDN = 3'd2;
    localparam logic [2:0] RM_RUP = 3'd3;
    localparam logic [2:0] RM_RMM = 3'd4;

    function automatic logic fp_is_nan(input logic [31:0] x);
        return (x[30:23] == 8'hFF) && (x[22:0] != 0);
    endfunction
    function automatic logic fp_is_snan(input logic [31:0] x);
        return fp_is_nan(x) && !x[22];
    endfunction
    function automatic logic fp_is_inf(input logic [31:0] x);
        return (x[30:23] == 8'hFF) && (x[22:0] == 0);
    endfunction
    function automatic logic fp_is_zero(input logic [31:0] x);
        return x[30:0] == 0;
    endfunction

    // -------------------------------------------------------------------------
    // Arredondamento + empacotamento.
    //   valor exato ~= mag * 2^wlsb; bits além da janela já foram reduzidos a
    //   um sticky no LSB de 'mag' pelo chamador.
    // -------------------------------------------------------------------------
    function automatic logic [31:0] fp_round_pack(input logic sign, input logic [95:0] mag,
                                                  input int wlsb, input logic [2:0] rm);
        int          msb, e, lsbw, sh;
        logic [95:0] m;
        logic        g, st, inc;
        logic [24:0] m2;
        int          bexp;
        if (mag == 0) return {sign, 31'b0};
        msb = 0;
        for (int i = 0; i < 96; i++) if (mag[i]) msb = i;
        e    = wlsb + msb;
        lsbw = (e < -126) ? -149 : e - 23;
        sh   = lsbw - wlsb;
        if (sh > 96) begin
            m = '0; g = 1'b0; st = 1'b1;
        end else if (sh == 96) begin
            m = '0; g = mag[95]; st = |mag[94:0];
        end else if (sh > 0) begin
            m  = mag >> sh;
            g  = mag[sh-1];
            st = (sh >= 2) ? |(mag & ((96'd1 << (sh - 1)) - 96'd1)) : 1'b0;
        end else begin
            m = mag << (-sh); g = 1'b0; st = 1'b0;
        end
        case (rm)
            RM_RTZ:  inc = 1'b0;
            RM_RDN:  inc = sign & (g | st);
            RM_RUP:  inc = !sign & (g | st);
            RM_RMM:  inc = g;
            default: inc = g & (st | m[0]);
        endcase
        m2 = {1'b0, m[23:0]} + {24'b0, inc};
        if (lsbw == -149) begin
            // subnormal (ou arredondado para o menor normal: o carry entra no expoente)
            return {sign, 8'b0, 23'b0} + {8'b0, m2[23:0]};
        end
        bexp = e + 126 + (m2[24] ? 2 : 1);
        if (bexp >= 255) begin
            case (rm)
                RM_RTZ:  return {sign, FP_MAXF[30:0]};
                RM_RDN:  return sign ? 32'hFF80_0000 : FP_MAXF;
                RM_RUP:  return sign ? {1'b1, FP_MAXF[30:0]} : 32'h7F80_0000;
                default: return {sign, 8'hFF, 23'b0};
            endcase
        end
        return {sign, 8'(bexp), m2[24] ? m2[23:1] : m2[22:0]};
    endfunction

    // Desempacota: mantissa inteira de 24 bits (bit oculto incluído) e expoente
    // não-polarizado tal que x = mant * 2^(exp-23). Subnormais: exp = -126.
    function automatic void fp_unpack(input logic [31:0] x, output logic [23:0] mant, output int exp);
        mant = {x[30:23] != 0, x[22:0]};
        exp  = (x[30:23] == 0) ? -126 : int'(x[30:23]) - 127;
    endfunction

    // Alinha X (48 bits) na janela: k >= 0 desloca à esquerda, k < 0 à direita com sticky.
    function automatic logic [95:0] fp_place(input logic [47:0] x, input int k);
        logic [95:0] w;
        w = {48'b0, x};
        if (k >= 0) return w << k;
        if (-k >= 48) return {95'b0, x != 0};
        return (w >> (-k)) | {95'b0, |(w & ((96'd1 << (-k)) - 96'd1))};
    endfunction

    // -------------------------------------------------------------------------
    // FMA fundido: a*b + c com um único arredondamento.
    // Os sinais para FMSUB/FNMADD/FNMSUB são aplicados pelo chamador.
    // -------------------------------------------------------------------------
    function automatic logic [31:0] fp_fma(input logic [31:0] a, input logic [31:0] b,
                                           input logic [31:0] c, input logic [2:0] rm);
        logic               sp, sc;
        logic [23:0]        ma, mb, mc;
        int                 ea, eb, ec, ep, ecl, top, wl;
        logic [47:0]        p;
        logic [95:0]        pw, cw, mag;
        logic signed [97:0] sum;
        if (fp_is_nan(a) || fp_is_nan(b) || fp_is_nan(c)) return FP_QNAN;
        if ((fp_is_inf(a) && fp_is_zero(b)) || (fp_is_inf(b) && fp_is_zero(a))) return FP_QNAN;
        sp = a[31] ^ b[31];
        sc = c[31];
        if (fp_is_inf(a) || fp_is_inf(b)) begin
            if (fp_is_inf(c) && sc != sp) return FP_QNAN;
            return {sp, 8'hFF, 23'b0};
        end
        if (fp_is_inf(c)) return {sc, 8'hFF, 23'b0};
        fp_unpack(a, ma, ea);
        fp_unpack(b, mb, eb);
        fp_unpack(c, mc, ec);
        p   = ma * mb;
        ep  = ea + eb - 46;
        ecl = ec - 23;
        if (p == 0 && mc == 0) return {(sp == sc) ? sp : (rm == RM_RDN), 31'b0};
        if (p == 0)       top = ecl + 23;
        else if (mc == 0) top = ep + 47;
        else              top = (ep + 47 > ecl + 23) ? ep + 47 : ecl + 23;
        wl  = top - 93;
        pw  = fp_place(p, ep - wl);
        cw  = fp_place({24'b0, mc}, ecl - wl);
        sum = (sp ? -$signed({2'b0, pw}) : $signed({2'b0, pw}))
            + (sc ? -$signed({2'b0, cw}) : $signed({2'b0, cw}));
        if (sum == 0) return {(sp == sc) ? sp : (rm == RM_RDN), 31'b0};
        mag = sum[97] ? 96'(-sum) : 96'(sum);
        return fp_round_pack(sum[97], mag, wl, rm);
    endfunction

    function automatic logic [31:0] fp_add(input logic [31:0] a, input logic [31:0] b, input logic [2:0] rm);
        return fp_fma(a, FP_ONE, b, rm);
    endfunction
    function automatic logic [31:0] fp_mul(input logic [31:0] a, input logic [31:0] b, input logic [2:0] rm);
        // produto zero exato: o sinal é sempre sa^sb (somar -0 erraria em RDN)
        if ((fp_is_zero(a) && !fp_is_inf(b) && !fp_is_nan(b)) ||
            (fp_is_zero(b) && !fp_is_inf(a) && !fp_is_nan(a)))
            return {a[31] ^ b[31], 31'b0};
        return fp_fma(a, b, 32'h8000_0000, rm);
    endfunction

    // Inteiro de 64 bits (com ou sem sinal) -> float
    function automatic logic [31:0] fp_from_int64(input logic [63:0] x, input logic is_signed, input logic [2:0] rm);
        logic        s;
        logic [63:0] m;
        s = is_signed & x[63];
        m = s ? -x : x;
        return fp_round_pack(s, {32'b0, m}, 0, rm);
    endfunction
    function automatic logic [31:0] fp_from_int(input logic [31:0] x, input logic is_signed, input logic [2:0] rm);
        return fp_from_int64(is_signed ? {{32{x[31]}}, x} : {32'b0, x}, is_signed, rm);
    endfunction

    // float -> inteiro de 32 bits com saturação RISC-V (FCVT.W[U].S)
    function automatic logic [31:0] fp_to_int(input logic [31:0] a, input logic is_signed, input logic [2:0] rm);
        logic [23:0] ma;
        int          ea, sh;
        logic [63:0] iv;
        logic        g, st, inc, s;
        logic [95:0] w;
        s = a[31];
        if (fp_is_nan(a)) return is_signed ? 32'h7FFF_FFFF : 32'hFFFF_FFFF;
        if (fp_is_inf(a)) return is_signed ? (s ? 32'h8000_0000 : 32'h7FFF_FFFF) : (s ? 32'h0 : 32'hFFFF_FFFF);
        fp_unpack(a, ma, ea);
        sh = ea - 23;
        if (sh >= 0) begin
            if (sh > 40) iv = 64'hFFFF_FFFF_FFFF;
            else         iv = {40'b0, ma} << sh;
            g = 1'b0; st = 1'b0;
        end else if (-sh > 25) begin
            iv = 0; g = 1'b0; st = (ma != 0);
        end else begin
            w  = {72'b0, ma};
            iv = 64'(w >> (-sh));
            g  = w[-sh-1];
            st = (-sh >= 2) ? |(w & ((96'd1 << (-sh - 1)) - 96'd1)) : 1'b0;
        end
        case (rm)
            RM_RTZ:  inc = 1'b0;
            RM_RDN:  inc = s & (g | st);
            RM_RUP:  inc = !s & (g | st);
            RM_RMM:  inc = g;
            default: inc = g & (st | iv[0]);
        endcase
        iv = iv + {63'b0, inc};
        if (is_signed) begin
            if (!s && iv > 64'h7FFF_FFFF) return 32'h7FFF_FFFF;
            if (s && iv > 64'h8000_0000)  return 32'h8000_0000;
            return s ? -iv[31:0] : iv[31:0];
        end
        if (s) return 32'h0;
        if (iv > 64'hFFFF_FFFF) return 32'hFFFF_FFFF;
        return iv[31:0];
    endfunction

    // Comparações (sinalizam nada; NaN => falso)
    function automatic logic fp_eq(input logic [31:0] a, input logic [31:0] b);
        if (fp_is_nan(a) || fp_is_nan(b)) return 1'b0;
        return (a == b) || (fp_is_zero(a) && fp_is_zero(b));
    endfunction
    function automatic logic fp_lt(input logic [31:0] a, input logic [31:0] b);
        if (fp_is_nan(a) || fp_is_nan(b)) return 1'b0;
        if (fp_is_zero(a) && fp_is_zero(b)) return 1'b0;
        if (a[31] != b[31]) return a[31];
        return a[31] ? (a[30:0] > b[30:0]) : (a[30:0] < b[30:0]);
    endfunction
    function automatic logic fp_le(input logic [31:0] a, input logic [31:0] b);
        return fp_lt(a, b) || fp_eq(a, b);
    endfunction

    // Cor: float -> unorm8 = floor(clamp(f,0,1)*255 + 0,5), exato
    function automatic logic [7:0] fp_to_unorm8(input logic [31:0] f);
        logic [31:0] m;
        logic [4:0]  sh;
        logic [8:0]  t;
        if (f[31] || fp_is_nan(f) || f[30:23] < 8'd117) return 8'd0;   // f < 2^-10
        if (f[30:23] >= 8'd127) return 8'd255;
        m  = {1'b1, f[22:0], 8'b0} - {8'b0, 1'b1, f[22:0]};            // mantissa * 255
        sh = 5'(8'd126 - f[30:23]);                                    // 0..9
        t  = 9'((m >> sh) >> 23);
        return 8'((t + 9'd1) >> 1);
    endfunction
    // unorm8 -> float = c/255 arredondado (a expansão binária de c/255 repete o byte c)
    function automatic logic [31:0] fp_from_unorm8(input logic [7:0] c);
        logic [39:0] r;
        logic [2:0]  lz;
        logic [30:0] v;
        if (c == 0) return 32'h0;
        lz = 3'd0;
        for (int i = 0; i < 8; i++) if (c[i]) lz = 3'(7 - i);
        r = {5{c}} << lz;
        v = {8'(8'd126 - 8'(lz)), r[38:16]} + {30'b0, r[15]};
        return {1'b0, v};
    endfunction
    // produto de 4 canais unorm8 (a*b/255 arredondado)
    function automatic logic [31:0] unorm8x4_mul(input logic [31:0] a, input logic [31:0] b);
        logic [31:0] o;
        logic [15:0] p;
        for (int i = 0; i < 4; i++) begin
            p = a[i*8 +: 8] * b[i*8 +: 8] + 16'd128;
            o[i*8 +: 8] = 8'((p + (p >> 8)) >> 8);
        end
        return o;
    endfunction

    // FMIN/FMAX (RISC-V >= 2.2: NaN só se ambos forem NaN; -0 < +0)
    function automatic logic [31:0] fp_minmax(input logic [31:0] a, input logic [31:0] b, input logic is_max);
        if (fp_is_nan(a) && fp_is_nan(b)) return FP_QNAN;
        if (fp_is_nan(a)) return b;
        if (fp_is_nan(b)) return a;
        if (fp_is_zero(a) && fp_is_zero(b))
            return is_max ? {a[31] & b[31], 31'b0} : {a[31] | b[31], 31'b0};
        return (fp_lt(a, b) ^ is_max) ? a : b;
    endfunction

    function automatic logic [9:0] fp_class(input logic [31:0] a);
        logic       s, ez, ef, fz;
        logic [9:0] r;
        s  = a[31];
        ez = a[30:23] == 0;
        ef = a[30:23] == 8'hFF;
        fz = a[22:0] == 0;
        r = '0;
        r[0] = s & ef & fz;
        r[1] = s & !ez & !ef;
        r[2] = s & ez & !fz;
        r[3] = s & ez & fz;
        r[4] = !s & ez & fz;
        r[5] = !s & ez & !fz;
        r[6] = !s & !ez & !ef;
        r[7] = !s & ef & fz;
        r[8] = ef & !fz & !a[22];
        r[9] = ef & !fz & a[22];
        return r;
    endfunction

    // zeros à esquerda de um valor de 128 bits, em árvore (x != 0; com x = 0 devolve 127)
    function automatic logic [6:0] lzc128(input logic [127:0] x);
        logic [127:0]      nz;
        logic [127:0][6:0] c;
        nz = x; c = '0;
        for (int k = 0; k < 7; k++)
            for (int i = 0; i < (64 >> k); i++) begin
                c[i]  = nz[2*i+1] ? c[2*i+1] : (c[2*i] | (7'd1 << k));
                nz[i] = nz[2*i+1] | nz[2*i];
            end
        return c[0];
    endfunction

    // soma de 96 bits com seleção de carry a cada 24: devolve a+b (r0) e a+b+1 (r1)
    function automatic logic [191:0] add2_96(input logic [95:0] a, input logic [95:0] b);
        logic [95:0] r0, r1;
        logic        c0, c1;
        c0 = 1'b0; c1 = 1'b1;
        for (int i = 0; i < 4; i++) begin
            logic [24:0] s0, s1;
            s0 = {1'b0, a[i*24 +: 24]} + {1'b0, b[i*24 +: 24]};
            s1 = {1'b0, a[i*24 +: 24]} + {1'b0, b[i*24 +: 24]} + 25'd1;
            r0[i*24 +: 24] = c0 ? s1[23:0] : s0[23:0];
            r1[i*24 +: 24] = c1 ? s1[23:0] : s0[23:0];
            c0 = c0 ? s1[24] : s0[24];
            c1 = c1 ? s1[24] : s0[24];
        end
        return {r1, r0};
    endfunction

endpackage
