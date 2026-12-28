`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_l2
 * @brief L2 compartilhado: crossbar NP portas -> NB bancos (intercalados por linha).
 *
 *  Cada banco tem um árbitro round-robin entre as portas que o endereçam; cada
 *  porta tem um árbitro round-robin entre os bancos com resposta para ela.
 *  Requisições de uma porta para o MESMO banco permanecem em ordem.
 */
module krypton_l2
    import krypton_pkg::*;
#(
    parameter int NP      = 4,     // portas de clientes
    parameter int NB      = 4,     // bancos
    parameter int BANK_KB = 64,
    parameter int WAYS    = 8,
    parameter int NMSHR   = 8
)(
    input  wire                         clk,
    input  wire                         rst_n,

    input  wire  [NP-1:0]               req_valid,
    output logic [NP-1:0]               req_ready,
    input  mreq_t                       req [NP],
    output logic [NP-1:0]               rsp_valid,
    output mrsp_t                       rsp [NP],

    // lado da memória (um conjunto por banco)
    output logic [NB-1:0]               mrd_valid,
    input  wire  [NB-1:0]               mrd_ready,
    output logic [31:0]                 mrd_addr [NB],
    output logic [$clog2(NMSHR)-1:0]    mrd_id   [NB],
    input  wire  [NB-1:0]               mrd_rsp_valid,
    output logic [NB-1:0]               mrd_rsp_ready,
    input  wire  [$clog2(NMSHR)-1:0]    mrd_rsp_id   [NB],
    input  wire  [511:0]                mrd_rsp_data [NB],
    output logic [NB-1:0]               mwr_valid,
    input  wire  [NB-1:0]               mwr_ready,
    output logic [31:0]                 mwr_addr [NB],
    output logic [511:0]                mwr_data [NB],
    input  wire  [NB-1:0]               mwr_ack,

    input  wire                         flush_req,
    input  wire                         flush_inval,
    output logic                        flush_done,
    output logic                        busy,
    output logic [31:0]                 perf_hits,
    output logic [31:0]                 perf_misses
);
    localparam int PW = (NP > 1) ? $clog2(NP) : 1;
    localparam int BW = (NB > 1) ? $clog2(NB) : 1;

    function automatic int bank_of(input logic [31:0] a);
        return (NB > 1) ? int'(a[6 +: BW]) : 0;
    endfunction

    // ------------------------- requisições -------------------------
    logic [NB-1:0]     b_req_valid, b_req_ready;
    mreq_t             b_req  [NB];
    logic [PW-1:0]     b_port [NB];
    logic [PW-1:0]     b_last [NB];
    logic [NP-1:0]     gnt [NB];

    // Round-robin: o primeiro pedido depois do último atendido. Primeiro escolhe (one-hot), depois
    // seleciona o dado com AND-OR: o pacote largo passa por um único nível de seleção.
    always_comb begin
        req_ready = '0;
        for (int b = 0; b < NB; b++) begin
            logic [NP-1:0] rq, hi;
            for (int p = 0; p < NP; p++) begin
                rq[p] = req_valid[p] && bank_of(req[p].addr) == b;
                hi[p] = rq[p] && PW'(p) > b_last[b];
            end
            gnt[b] = (hi != '0) ? hi & (~hi + 1'b1) : rq & (~rq + 1'b1);
            b_req_valid[b] = |rq;
            b_req[b] = '0; b_port[b] = '0;
            for (int p = 0; p < NP; p++) begin
                b_req[b]  = b_req[b]  | (req[p] & {$bits(mreq_t){gnt[b][p]}});
                b_port[b] = b_port[b] | (PW'(p) & {PW{gnt[b][p]}});
            end
            if (b_req_ready[b]) req_ready = req_ready | gnt[b];
        end
    end

    // ------------------------- respostas -------------------------
    logic [NB-1:0]     b_rsp_valid, b_rsp_ready;
    mrsp_t             b_rsp  [NB];
    logic [PW-1:0]     b_rsp_port [NB];
    logic [BW-1:0]     p_last [NP];

    always_comb begin
        b_rsp_ready = '0;
        for (int p = 0; p < NP; p++) begin
            logic [NB-1:0] rq, hi, g;
            for (int b = 0; b < NB; b++) begin
                rq[b] = b_rsp_valid[b] && b_rsp_port[b] == PW'(p);
                hi[b] = rq[b] && BW'(b) > p_last[p];
            end
            g = (hi != '0) ? hi & (~hi + 1'b1) : rq & (~rq + 1'b1);
            rsp_valid[p] = |rq;
            rsp[p] = '0;
            for (int b = 0; b < NB; b++) rsp[p] = rsp[p] | (b_rsp[b] & {$bits(mrsp_t){g[b]}});
            b_rsp_ready = b_rsp_ready | g;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int b = 0; b < NB; b++) b_last[b] <= '0;
            for (int p = 0; p < NP; p++) p_last[p] <= '0;
        end else begin
            for (int b = 0; b < NB; b++)
                if (b_req_valid[b] && b_req_ready[b]) b_last[b] <= b_port[b];
            for (int b = 0; b < NB; b++)
                if (b_rsp_valid[b] && b_rsp_ready[b]) p_last[b_rsp_port[b]] <= BW'(b);
        end
    end

    // ------------------------- bancos -------------------------
    logic [NB-1:0]  b_flush_done, b_busy;
    logic [31:0]    b_hits [NB], b_misses [NB];

    for (genvar b = 0; b < NB; b++) begin : g_bank
        krypton_l2_bank #(
            .SIZE_KB(BANK_KB), .WAYS(WAYS), .NMSHR(NMSHR), .NB(NB), .PORT_W(PW), .BANK_ID(b)
        ) u_bank (
            .clk(clk), .rst_n(rst_n),
            .req_valid(b_req_valid[b]), .req_ready(b_req_ready[b]), .req(b_req[b]), .req_port(b_port[b]),
            .rsp_valid(b_rsp_valid[b]), .rsp_ready(b_rsp_ready[b]), .rsp(b_rsp[b]), .rsp_port(b_rsp_port[b]),
            .mrd_valid(mrd_valid[b]), .mrd_ready(mrd_ready[b]), .mrd_addr(mrd_addr[b]), .mrd_id(mrd_id[b]),
            .mrd_rsp_valid(mrd_rsp_valid[b]), .mrd_rsp_ready(mrd_rsp_ready[b]),
            .mrd_rsp_id(mrd_rsp_id[b]), .mrd_rsp_data(mrd_rsp_data[b]),
            .mwr_valid(mwr_valid[b]), .mwr_ready(mwr_ready[b]), .mwr_addr(mwr_addr[b]),
            .mwr_data(mwr_data[b]), .mwr_ack(mwr_ack[b]),
            .flush_req(flush_req), .flush_inval(flush_inval), .flush_done(b_flush_done[b]),
            .busy(b_busy[b]), .perf_hits(b_hits[b]), .perf_misses(b_misses[b])
        );
    end

    always_comb begin
        perf_hits = '0; perf_misses = '0;
        for (int b = 0; b < NB; b++) begin perf_hits += b_hits[b]; perf_misses += b_misses[b]; end
    end
    assign flush_done = &b_flush_done;
    assign busy       = |b_busy;

endmodule
