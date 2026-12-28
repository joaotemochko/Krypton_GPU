`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_int_lane
 * @brief Parte inteira de uma lane: ALU (combinacional), MUL (2 estágios) e DIV/REM iterativo.
 *
 *  O controle (validade, operação, contadores) é comum a todas as lanes e fica no núcleo.
 *  Uma lane inativa recebe *_start = 0 e não troca os registradores.
 */
module krypton_int_lane
    import krypton_pkg::*;
    import krypton_fp_pkg::*;
(
    input  wire         clk,
    // ALU
    input  wire  [4:0]  alu_op,
    input  wire  [31:0] alu_a, alu_b, alu_imm, alu_tgt, alu_pc4,  // tgt = pc + imm
    input  wire         alu_use_imm,
    output logic [31:0] alu_r,
    output logic        alu_tk,        // desvio condicional tomado
    output logic [31:0] alu_jalr,      // destino do JALR
    // MUL
    input  wire         mul_start,
    input  wire  [4:0]  mul_op,
    input  wire  [31:0] mul_a, mul_b,
    input  wire  [4:0]  mul_op1,       // operação no 2º estágio
    output logic [31:0] mul_r,         // combinacional a partir do 1º estágio
    // DIV
    input  wire         div_start, div_step,
    input  wire         div_signed, div_rem,
    input  wire  [31:0] div_a, div_b,
    output logic [31:0] div_r
);
    // ---------------- ALU ----------------
    // um somador serve ADD/SUB/SLT/desvios
    wire  [31:0] a   = alu_a;
    wire  [31:0] b   = alu_use_imm ? alu_imm : alu_b;
    wire         sub = !(alu_op == ALU_ADD || alu_op == ALU_JALR);
    wire  [31:0] bx  = (alu_op == ALU_JALR) ? alu_imm : b;
    wire  [32:0] s   = {1'b0, a} + {1'b0, sub ? ~bx : bx} + 33'(sub);
    wire         ltu = !s[32];
    wire         lt  = (a[31] != bx[31]) ? a[31] : ltu;
    wire         eq  = (a == b);
    // um deslocador à direita; SLL inverte a ordem dos bits
    logic [31:0] sh_i, sh_o, sh_r;
    always_comb begin
        for (int i = 0; i < 32; i++) sh_r[i] = a[31-i];
        sh_i = (alu_op == ALU_SLL) ? sh_r : a;
        sh_o = 32'($signed({(alu_op == ALU_SRA) && a[31], sh_i}) >>> b[4:0]);
    end
    assign alu_jalr = {s[31:1], 1'b0};
    always_comb begin
        case (alu_op)
            ALU_ADD, ALU_SUB: alu_r = s[31:0];
            ALU_SLL: for (int i = 0; i < 32; i++) alu_r[i] = sh_o[31-i];
            ALU_SRL, ALU_SRA: alu_r = sh_o;
            ALU_SLT:   alu_r = {31'b0, lt};
            ALU_SLTU:  alu_r = {31'b0, ltu};
            ALU_XOR:   alu_r = a ^ b;
            ALU_OR:    alu_r = a | b;
            ALU_AND:   alu_r = a & b;
            ALU_LUI:   alu_r = alu_imm;
            ALU_AUIPC: alu_r = alu_tgt;
            default:   alu_r = alu_pc4;        // JAL/JALR (link)
        endcase
        case (alu_op)
            ALU_BEQ:  alu_tk = eq;
            ALU_BNE:  alu_tk = !eq;
            ALU_BLT:  alu_tk = lt;
            ALU_BGE:  alu_tk = !lt;
            ALU_BLTU: alu_tk = ltu;
            ALU_BGEU: alu_tk = !ltu;
            default:  alu_tk = 1'b0;
        endcase
    end

    // ---------------- MUL ----------------
    logic signed [49:0] lo, hi;
    logic        [31:0] m8;
    wire signed  [32:0] sa = {(mul_op != MD_MULHU) && mul_a[31], mul_a};
    wire signed  [32:0] sb = {(mul_op != MD_MULHU) && (mul_op != MD_MULHSU) && mul_b[31], mul_b};
    always_ff @(posedge clk) if (mul_start) begin
        if (mul_op == MD_MUL8) m8 <= unorm8x4_mul(mul_a, mul_b);
        else begin
            lo <= 50'(sa * $signed({1'b0, sb[15:0]}));
            hi <= 50'(sa * $signed(sb[32:16]));
        end
    end
    wire signed [66:0] p = 67'(lo) + (67'(hi) <<< 16);
    assign mul_r = (mul_op1 == MD_MUL8) ? m8 : (mul_op1 == MD_MUL) ? p[31:0] : p[63:32];

    // ---------------- DIV/REM (1 bit por ciclo) ----------------
    // 'n' guarda o dividendo e recebe o quociente por baixo; divisor 0 dá q = ~0 e resto = |a|
    logic [31:0] n, r, d;
    logic        nq, nr, z;
    wire  [32:0] r2 = {r, n[31]};
    wire  [33:0] df = {1'b0, r2} - {2'b0, d};
    always_ff @(posedge clk) begin
        if (div_start) begin
            n  <= (div_signed && div_a[31]) ? -div_a : div_a;
            d  <= (div_signed && div_b[31]) ? -div_b : div_b;
            r  <= '0;
            nq <= div_signed && (div_a[31] ^ div_b[31]);
            nr <= div_signed && div_a[31];
            z  <= (div_b == 0);
        end else if (div_step) begin
            r <= df[33] ? r2[31:0] : df[31:0];
            n <= {n[30:0], !df[33]};
        end
    end
    assign div_r = div_rem ? (nr ? -r : r) : z ? 32'hFFFF_FFFF : (nq ? -n : n);
endmodule
