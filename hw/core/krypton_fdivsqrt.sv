`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_fdivsqrt
 * @brief FDIV.S / FSQRT.S para NT lanes em paralelo (lockstep).
 *
 *  Recorrência de dígitos radix-2 (1 bit/ciclo): 27 iterações para divisão,
 *  28 para raiz. O resto vira sticky e o arredondamento final usa
 *  fp_round_pack, logo o resultado é corretamente arredondado.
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
    output logic [NT-1:0][31:0]  result
);
    logic [5:0]  cnt;
    logic        op_sqrt;
    logic [2:0]  op_rm;

    // estado por lane
    logic [NT-1:0]       special;     // resultado já conhecido
    logic [NT-1:0][31:0] spec_val;
    logic [NT-1:0]       sgn;
    int                  expo [NT];   // expoente do LSB do quociente/raiz
    logic [NT-1:0][27:0] q;           // quociente/raiz parcial
    logic [NT-1:0][57:0] rem;         // resto parcial
    logic [NT-1:0][24:0] dvs;         // divisor
    logic [NT-1:0][55:0] rad;         // radicando (sqrt) consumido 2 bits/ciclo

    // normaliza a mantissa (subnormais) para [2^23, 2^24)
    function automatic void norm(input logic [31:0] x, output logic [23:0] m, output int e);
        int lz;
        fp_unpack(x, m, e);
        lz = 0;
        for (int i = 23; i >= 0; i--) if (m[i]) begin lz = 23 - i; break; end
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
                cnt     <= is_sqrt ? 6'd28 : 6'd27;
                for (int l = 0; l < NT; l++) begin
                    logic [23:0] ma, mb;
                    int          ea, eb;
                    special[l] <= 1'b0;
                    spec_val[l] <= '0;
                    q[l] <= '0;
                    if (!is_sqrt) begin
                        sgn[l] <= a[l][31] ^ b[l][31];
                        if (fp_is_nan(a[l]) || fp_is_nan(b[l]) ||
                            (fp_is_inf(a[l]) && fp_is_inf(b[l])) ||
                            (fp_is_zero(a[l]) && fp_is_zero(b[l]))) begin
                            special[l] <= 1'b1; spec_val[l] <= FP_QNAN;
                        end else if (fp_is_inf(a[l]) || fp_is_zero(b[l])) begin
                            special[l] <= 1'b1; spec_val[l] <= {a[l][31] ^ b[l][31], 8'hFF, 23'b0};
                        end else if (fp_is_zero(a[l]) || fp_is_inf(b[l])) begin
                            special[l] <= 1'b1; spec_val[l] <= {a[l][31] ^ b[l][31], 31'b0};
                        end
                        norm(a[l], ma, ea);
                        norm(b[l], mb, eb);
                        // a/b = (ma/mb) * 2^(ea-eb); quociente Q = floor(ma*2^26/mb)
                        rem[l]  <= {34'b0, ma};
                        dvs[l]  <= {1'b0, mb};
                        expo[l] <= ea - eb - 26;
                    end else begin
                        sgn[l] <= 1'b0;
                        if (fp_is_nan(a[l]) || (a[l][31] && !fp_is_zero(a[l]))) begin
                            special[l] <= 1'b1; spec_val[l] <= FP_QNAN;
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
                    if (!op_sqrt) begin
                        if (rem[l] >= {33'b0, dvs[l]}) begin
                            q[l]   <= {q[l][26:0], 1'b1};
                            rem[l] <= (rem[l] - {33'b0, dvs[l]}) << 1;
                        end else begin
                            q[l]   <= {q[l][26:0], 1'b0};
                            rem[l] <= rem[l] << 1;
                        end
                    end else begin
                        logic [57:0] r2, trial;
                        r2    = {rem[l][55:0], rad[l][55:54]};
                        trial = {28'b0, q[l], 2'b01};
                        rad[l] <= rad[l] << 2;
                        if (r2 >= trial) begin
                            rem[l] <= r2 - trial;
                            q[l]   <= {q[l][26:0], 1'b1};
                        end else begin
                            rem[l] <= r2;
                            q[l]   <= {q[l][26:0], 1'b0};
                        end
                    end
                end
                cnt <= cnt - 1;
                if (cnt == 1) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end
            end
        end
    end

    // arredondamento final (combinacional sobre o estado final)
    always_comb begin
        for (int l = 0; l < NT; l++) begin
            logic [95:0] mag;
            mag = {67'b0, q[l], rem[l] != 0};
            result[l] = special[l] ? spec_val[l] : fp_round_pack(sgn[l], mag, expo[l] - 1, op_rm);
        end
    end

endmodule
