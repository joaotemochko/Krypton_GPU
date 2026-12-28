// Caixas-pretas das memórias para a síntese: área e energia vêm do modelo em syn/flow.py
(* blackbox *) module krypton_rf_3r1w #(parameter DEPTH = 256, parameter W = 32, parameter AW = $clog2(DEPTH))(
    input wire clk, input wire we, input wire [AW-1:0] wa, input wire [W-1:0] wd,
    input wire [2:0] re, input wire [AW-1:0] ra0, ra1, ra2, output wire [W-1:0] rd0, rd1, rd2);
endmodule
(* blackbox *) module krypton_ram_1r1w #(parameter DEPTH = 64, parameter W = 512, parameter WE_W = 8,
                          parameter AW = (DEPTH > 1) ? $clog2(DEPTH) : 1)(
    input wire clk, input wire re, input wire [AW-1:0] ra, output wire [W-1:0] rd,
    input wire [W/WE_W-1:0] we, input wire [AW-1:0] wa, input wire [W-1:0] wd);
endmodule
(* blackbox *) module krypton_rf_1w #(parameter DEPTH = 8, parameter W = 32, parameter WE_W = 32, parameter NR = 1,
                       parameter AW = (DEPTH > 1) ? $clog2(DEPTH) : 1)(
    input wire clk, input wire [W/WE_W-1:0] we, input wire [AW-1:0] wa, input wire [W-1:0] wd,
    input wire [NR*AW-1:0] ra, output wire [NR*W-1:0] rd);
endmodule
