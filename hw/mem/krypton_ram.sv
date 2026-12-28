`timescale 1ns/1ps
`default_nettype none

/**
 * Memórias da Krypton. Todo array grande passa por estes módulos, então trocar a
 * implementação (macros de SRAM, latches, BRAM) não mexe no resto do RTL. O fluxo
 * de síntese (syn/) os trata como macros e estima área e energia pelo tamanho.
 */

// Banco de registradores: 3 leituras combinacionais + 1 escrita
module krypton_rf_3r1w #(
    parameter int DEPTH = 256,
    parameter int W     = 32,
    parameter int AW    = $clog2(DEPTH)
)(
    input  wire           clk,
    input  wire           we,
    input  wire  [AW-1:0] wa,
    input  wire  [W-1:0]  wd,
    input  wire  [2:0]    re,          // porta sem leitura entrega zero e não gasta energia
    input  wire  [AW-1:0] ra0, ra1, ra2,
    output logic [W-1:0]  rd0, rd1, rd2
);
    logic [W-1:0] mem [DEPTH];
    assign rd0 = re[0] ? mem[ra0] : '0;
    assign rd1 = re[1] ? mem[ra1] : '0;
    assign rd2 = re[2] ? mem[ra2] : '0;
    always_ff @(posedge clk) if (we) mem[wa] <= wd;
endmodule

// 1 leitura síncrona + 1 escrita com máscara por palavra de WE_W bits. Leitura e escrita no
// mesmo endereço e ciclo devolvem o dado NOVO (bypass fora do array).
module krypton_ram_1r1w #(
    parameter int DEPTH = 64,
    parameter int W     = 512,
    parameter int WE_W  = 8,
    parameter int AW    = (DEPTH > 1) ? $clog2(DEPTH) : 1
)(
    input  wire                clk,
    input  wire                re,
    input  wire  [AW-1:0]      ra,
    output logic [W-1:0]       rd,        // mantém o valor com re = 0
    input  wire  [W/WE_W-1:0]  we,
    input  wire  [AW-1:0]      wa,
    input  wire  [W-1:0]       wd
);
    logic [W-1:0]      mem [DEPTH];
    logic [W-1:0]      q, bd;
    logic [W/WE_W-1:0] bm;
    always_ff @(posedge clk) begin
        if (re) q <= mem[ra];
        for (int i = 0; i < W / WE_W; i++) if (we[i]) mem[wa][i*WE_W +: WE_W] <= wd[i*WE_W +: WE_W];
        if (re) begin
            bm <= (ra == wa) ? we : '0;
            if (|we && ra == wa) bd <= wd;
        end
    end
    always_comb
        for (int i = 0; i < W / WE_W; i++) rd[i*WE_W +: WE_W] = bm[i] ? bd[i*WE_W +: WE_W] : q[i*WE_W +: WE_W];
endmodule

// Array pequeno: NR leituras combinacionais + 1 escrita com máscara por campo de WE_W bits
module krypton_rf_1w #(
    parameter int DEPTH = 8,
    parameter int W     = 32,
    parameter int WE_W  = 32,
    parameter int NR    = 1,
    parameter int AW    = (DEPTH > 1) ? $clog2(DEPTH) : 1
)(
    input  wire                  clk,
    input  wire  [W/WE_W-1:0]    we,
    input  wire  [AW-1:0]        wa,
    input  wire  [W-1:0]         wd,
    input  wire  [NR-1:0][AW-1:0] ra,
    output logic [NR-1:0][W-1:0] rd
);
    logic [W-1:0] mem [DEPTH];
    always_comb for (int r = 0; r < NR; r++) rd[r] = mem[ra[r]];
    always_ff @(posedge clk)
        for (int i = 0; i < W / WE_W; i++) if (we[i]) mem[wa][i*WE_W +: WE_W] <= wd[i*WE_W +: WE_W];
endmodule
