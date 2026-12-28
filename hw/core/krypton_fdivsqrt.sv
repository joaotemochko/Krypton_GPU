`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_fdivsqrt
 * @brief FDIV.S / FSQRT.S para NT lanes em paralelo (lockstep).
 *
 *  Recorrência de dígitos com 2 bits por ciclo (dois passos radix-2 encadeados): 28
 *  bits de quociente ou raiz em 14 ciclos. O resto vira sticky e o arredondamento final usa
 *  um arredondador próprio, logo o resultado é corretamente arredondado.
 *  Protocolo: 'start' (com 'busy'=0) -> 'done' por 1 ciclo.
 */
module krypton_fdivsqrt
    import krypton_fp_pkg::*;
#(
    parameter int NT = 8
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  start,
    input  wire                  is_sqrt,
    input  wire  [2:0]           rm,
    input  wire  [NT-1:0][31:0]  a,
    input  wire  [NT-1:0][31:0]  b,
    output logic                 busy,
    output logic                 done,
    output logic [NT-1:0][31:0]  result,
    output logic [NT-1:0][4:0]   flags       // {NV, DZ, OF, UF, NX}
);
    logic [5:0]  cnt;
    logic        op_sqrt;
    logic [2:0]  op_rm;

    // estado por lane
    logic [NT-1:0]       special;     // resultado já conhecido
    logic [NT-1:0][31:0] spec_val;
    logic [NT-1:0][1:0]  spec_f;      // {NV, DZ}
    logic [NT-1:0]       sgn;
    logic signed [10:0]  expo [NT];   // expoente do LSB do quociente/raiz
    logic [NT-1:0][27:0] q;           // quociente/raiz parcial
    logic [NT-1:0][31:0] rem;         // resto parcial
    logic [NT-1:0][24:0] dvs;         // divisor
    logic [NT-1:0][55:0] rad;         // radicando (sqrt) consumido 2 bits/ciclo

    // normaliza a mantissa (subnormais) para [2^23, 2^24)
    function automatic void norm(input logic [31:0] x, output logic [23:0] m, output int e);
        int lz;
        fp_unpack(x, m, e);
        lz = int'(lzc128({m, 104'b0}));
        m = m << lz;
        e = e - lz;
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0;
            done <= 1'b0;
            cnt  <= '0;
        end else begin
            done <= 1'b0;
            if (start && !busy) begin
                busy    <= 1'b1;
                op_sqrt <= is_sqrt;
                op_rm   <= rm;
                cnt     <= 6'd14;
                for (int l = 0; l < NT; l++) begin
                    logic [23:0] ma, mb;
                    int          ea, eb;
                    special[l] <= 1'b0;
                    spec_val[l] <= '0;
                    spec_f[l] <= '0;
                    q[l] <= '0;
                    if (!is_sqrt) begin
                        sgn[l] <= a[l][31] ^ b[l][31];
                        if (fp_is_nan(a[l]) || fp_is_nan(b[l]) ||
                            (fp_is_inf(a[l]) && fp_is_inf(b[l])) ||
                            (fp_is_zero(a[l]) && fp_is_zero(b[l]))) begin
                            special[l] <= 1'b1; spec_val[l] <= FP_QNAN;
                            spec_f[l][1] <= fp_is_snan(a[l]) || fp_is_snan(b[l]) ||
                                            (!fp_is_nan(a[l]) && !fp_is_nan(b[l]));
                        end else if (fp_is_inf(a[l]) || fp_is_zero(b[l])) begin
                            spec_f[l][0] <= !fp_is_inf(a[l]);
                            special[l] <= 1'b1; spec_val[l] <= {a[l][31] ^ b[l][31], 8'hFF, 23'b0};
                        end else if (fp_is_zero(a[l]) || fp_is_inf(b[l])) begin
                            special[l] <= 1'b1; spec_val[l] <= {a[l][31] ^ b[l][31], 31'b0};
                        end
                        norm(a[l], ma, ea);
                        norm(b[l], mb, eb);
                        // a/b = (ma/mb) * 2^(ea-eb); quociente Q = floor(ma*2^27/mb)
                        rem[l]  <= {8'b0, ma};
                        dvs[l]  <= {1'b0, mb};
                        expo[l] <= ea - eb - 27;
                    end else begin
                        sgn[l] <= 1'b0;
                        if (fp_is_nan(a[l]) || (a[l][31] && !fp_is_zero(a[l]))) begin
                            special[l] <= 1'b1; spec_val[l] <= FP_QNAN;
                            spec_f[l][1] <= !fp_is_nan(a[l]) || fp_is_snan(a[l]);
                        end else if (fp_is_zero(a[l]) || fp_is_inf(a[l])) begin
                            special[l] <= 1'b1; spec_val[l] <= a[l];
                        end
                        norm(a[l], ma, ea);
                        // a = ma * 2^(ea-23); expoente par: E = ea-23 (ou -24 com ma<<1)
                        // raiz = isqrt(M << 30) * 2^((E-30)/2)
                        if (((ea - 23) & 1) != 0) begin
                            rad[l]  <= {7'b0, ma, 1'b0, 24'b0} << 6;
                            expo[l] <= (ea - 24 - 30) / 2;
                        end else begin
                            rad[l]  <= {8'b0, ma, 24'b0} << 6;
                            expo[l] <= (ea - 23 - 30) / 2;
                        end
                        rem[l] <= '0;
                    end
                end
            end else if (busy) begin
                for (int l = 0; l < NT; l++) begin
                    logic [31:0] r, r2, t;
                    logic [27:0] qq;
                    logic [55:0] rd;
                    logic        ge;
                    r = rem[l]; qq = q[l]; rd = rad[l];
                    for (int k = 0; k < 2; k++) begin
                        r2 = op_sqrt ? {r[29:0], rd[55:54]} : r;
                        t  = op_sqrt ? {2'b0, qq, 2'b01} : {7'b0, dvs[l]};
                        ge = (r2 >= t);
                        r  = ge ? r2 - t : r2;
                        if (!op_sqrt) r = r << 1;
                        qq = {qq[26:0], ge};
                        rd = rd << 2;
                    end
                    rem[l] <= r; q[l] <= qq;
                    if (op_sqrt) rad[l] <= rd;
                end
                cnt <= cnt - 1;
                if (cnt == 1) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end
            end
        end
    end

    // arredondamento final (combinacional sobre o estado final). O quociente
    // tem 28 bits (q em [2^26, 2^28)) e a raiz 28 (q em [2^27, 2^28)): basta alinhar.
    always_comb begin
        for (int l = 0; l < NT; l++) begin
            logic [27:0] n;
            logic        st, g, inc, nx, ovf, tiny, h, ht;
            int          e, sh;
            logic [55:0] w;
            logic [31:0] r;
            // normaliza: MSB em n[27]
            n = q[l]; e = expo[l] + 27;
            for (int i = 0; i < 2; i++) if (!n[27]) begin n = n << 1; e = e - 1; end
            // subnormal: desloca à direita até o expoente mínimo
            sh = (e < -126) ? -126 - e : 0;
            if (sh > 28) sh = 28;
            w  = {n, 28'b0} >> sh;
            st = (rem[l] != 0) || (|w[29:0]);
            g  = w[31]; h = w[30]; ht = st;
            case (op_rm)
                RM_RTZ:  inc = 1'b0;
                RM_RDN:  inc = sgn[l] & (g | h | st);
                RM_RUP:  inc = !sgn[l] & (g | h | st);
                RM_RMM:  inc = g;
                default: inc = g & (h | st | w[32]);
            endcase
            nx  = g | h | st;
            r   = {1'b0, (sh != 0 || !w[55]) ? 8'd0 : 8'(e + 127), w[54:32]} + {31'b0, inc};
            ovf = (e > 127) || (r[30:23] == 8'hFF);
            // tininess após o arredondamento com expoente ilimitado
            begin
                logic i2;
                case (op_rm)
                    RM_RTZ:  i2 = 1'b0;
                    RM_RDN:  i2 = sgn[l] & (h | ht);
                    RM_RUP:  i2 = !sgn[l] & (h | ht);
                    default: i2 = h;     // RNE (LSB = 1) e RMM
                endcase
                tiny = (sh != 0) && !((&w[54:32]) && g && i2);
            end
            flags[l] = '0;
            if (special[l]) begin
                result[l] = spec_val[l]; flags[l][4:3] = spec_f[l];
            end else if (ovf) begin
                result[l] = {sgn[l], 8'hFF, 23'b0};
                if (op_rm == RM_RTZ || (op_rm == RM_RDN && !sgn[l]) || (op_rm == RM_RUP && sgn[l]))
                    result[l] = {sgn[l], FP_MAXF[30:0]};
                flags[l] = 5'b00101;
            end else begin
                result[l] = {sgn[l], r[30:0]};
                flags[l] = {3'b0, tiny & nx, nx};
            end
        end
    end

endmodule
