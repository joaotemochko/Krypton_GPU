`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_mem_arb
 * @brief Árbitro N:1 do barramento de linhas. O índice da fonte vai em
 *        tag[TAG_W-1 -: 3]; as respostas são devolvidas pelo mesmo campo.
 *        Fontes usam apenas tag[TAG_W-4:0].
 */
module krypton_mem_arb
    import krypton_pkg::*;
#(
    parameter int N = 2
)(
    input  wire          clk,
    input  wire          rst_n,
    input  wire  [N-1:0] in_valid,
    output logic [N-1:0] in_ready,
    input  mreq_t        in_req [N],
    output logic [N-1:0] in_rsp_valid,
    output mrsp_t        in_rsp [N],
    output logic         out_valid,
    input  wire          out_ready,
    output mreq_t        out_req,
    input  wire          out_rsp_valid,
    input  mrsp_t        out_rsp
);
    localparam int SW = (N > 1) ? $clog2(N) : 1;
    logic [SW-1:0] last, sel;
    logic          any;

    always_comb begin
        any = 1'b0; sel = '0;
        for (int i = 1; i <= N; i++) begin
            int k;
            k = (int'(last) + i) % N;
            if (!any && in_valid[k]) begin any = 1'b1; sel = SW'(k); end
        end
        out_valid = any;
        out_req   = in_req[sel];
        out_req.tag[TAG_W-1 -: 3] = 3'(sel);
        in_ready  = '0;
        in_ready[sel] = any && out_ready;
        for (int k = 0; k < N; k++) begin
            in_rsp[k] = out_rsp;
            in_rsp[k].tag[TAG_W-1 -: 3] = '0;
            in_rsp_valid[k] = out_rsp_valid && (int'(out_rsp.tag[TAG_W-1 -: 3]) == k);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) last <= '0;
        else if (out_valid && out_ready) last <= sel;
    end
endmodule
