`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_icache
 * @brief Cache de instruções: entrega a palavra pedida e a seguinte (busca dupla).
 *
 *  - Linhas de 64 B, associativa por conjunto, substituição round-robin, uma falta por vez.
 *  - Dados em 4 bancos de SRAM síncrona de 128 bits. Cada busca lê só a via prevista (a
 *    última usada do conjunto) e só o banco da instrução (dois, se o par cruza a fronteira):
 *    até 1/8 da energia de ler as duas vias inteiras. Previsão errada custa 1 ciclo.
 *  - Acerto responde no ciclo seguinte ao aceite. 'inval' (com req_ready) limpa tudo em 1 ciclo.
 *  - 'meta' acompanha a requisição até a resposta. rsp_data[1] não vale se req_addr é a
 *    última palavra da linha.
 */
module krypton_icache
    import krypton_pkg::*;
#(
    parameter int SIZE_KB = 16,
    parameter int WAYS    = 2,
    parameter int META_W  = 1
)(
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire                 req_valid,
    output logic                req_ready,
    input  wire                 inval,        // aceito quando req_ready e !req_valid
    input  wire  [31:0]         req_addr,
    input  wire  [META_W-1:0]   req_meta,

    output logic                rsp_valid,
    output logic [1:0][31:0]    rsp_data,
    output logic [META_W-1:0]   rsp_meta,

    output logic                mreq_valid,
    input  wire                 mreq_ready,
    output mreq_t               mreq,
    input  wire                 mrsp_valid,
    input  mrsp_t               mrsp,

    output logic [31:0]         perf_hits,
    output logic [31:0]         perf_misses
);
    localparam int LINES = SIZE_KB * 1024 / LINE_BYTES;
    localparam int SETS  = LINES / WAYS;
    localparam int IDX_W = $clog2(SETS);
    localparam int TG_W  = 32 - 6 - IDX_W;
    localparam int WAY_W = (WAYS > 1) ? $clog2(WAYS) : 1;

    logic [WAYS-1:0][TG_W-1:0] tags;
    logic [WAYS-1:0]     val_a [SETS];
    logic [WAY_W-1:0]    rr    [SETS];
    logic [WAY_W-1:0]    mru   [SETS];

    logic                r_valid, r_sent;
    logic [31:0]         r_addr;
    logic [META_W-1:0]   r_meta;
    logic [WAY_W-1:0]    r_way;        // via lida dos dados

    function automatic logic [IDX_W-1:0] f_idx(input logic [31:0] a);
        return a[6 +: IDX_W] ^ a[6 + IDX_W +: IDX_W];
    endfunction
    wire [IDX_W-1:0] idx = f_idx(r_addr);
    wire [IDX_W-1:0] qix = f_idx(req_addr);
    wire [TG_W-1:0]  tg  = r_addr[31 -: TG_W];

    logic                hit;
    logic [WAY_W-1:0]    hway;
    always_comb begin
        hit = 1'b0; hway = '0;
        for (int w = 0; w < WAYS; w++)
            if (val_a[idx][w] && tags[w] == tg) begin hit = 1'b1; hway = WAY_W'(w); end
    end
    wire fill   = r_valid && r_sent && mrsp_valid;
    wire good   = r_valid && !r_sent && hit && hway == r_way;
    wire reread = r_valid && !r_sent && hit && hway != r_way;
    wire miss   = r_valid && !r_sent && !hit;

    krypton_rf_1w #(.DEPTH(SETS), .W(WAYS * TG_W), .WE_W(TG_W)) u_tag (
        .clk(clk), .we(fill ? WAYS'(1) << rr[idx] : '0), .wa(idx), .wd({WAYS{tg}}), .ra(idx), .rd(tags));

    assign rsp_valid = good || fill;
    assign rsp_meta  = r_meta;
    assign req_ready = !r_valid || rsp_valid;
    assign mreq_valid = miss;
    always_comb begin
        mreq      = '0;
        mreq.addr = {r_addr[31:6], 6'b0};
        mreq.tag  = TAG_W'(1);
    end

    // dados
    wire               acc = req_ready && req_valid;
    wire [31:0]        ra_addr = reread ? r_addr : req_addr;
    wire [WAY_W-1:0]   ra_way  = reread ? hway : mru[qix];
    logic [3:0][127:0] dq;
    for (genvar b = 0; b < 4; b++) begin : g_bank
        // o par cruza para o banco seguinte só quando começa na 4ª palavra do banco
        wire use_b = ra_addr[5:4] == 2'(b) || (ra_addr[3:2] == 2'd3 && ra_addr[5:4] == 2'(b) - 2'd1 && b != 0);
        krypton_ram_1r1w #(.DEPTH(LINES), .W(128), .WE_W(128)) u_data (
            .clk(clk), .re((acc || reread) && use_b), .ra({f_idx(ra_addr), ra_way}), .rd(dq[b]),
            .we(fill), .wa({idx, rr[idx]}), .wd(mrsp.rdata[b*128 +: 128]));
    end
    logic [511:0] line;
    assign line = fill ? mrsp.rdata : dq;
    assign rsp_data[0] = line[r_addr[5:2]*32 +: 32];
    assign rsp_data[1] = line[(r_addr[5:2] + 4'd1)*32 +: 32];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_valid <= 1'b0; r_sent <= 1'b0;
            perf_hits <= '0; perf_misses <= '0;
            for (int s = 0; s < SETS; s++) begin val_a[s] <= '0; rr[s] <= '0; mru[s] <= '0; end
        end else begin
            if (good) perf_hits <= perf_hits + 1;
            if (miss && mreq_ready) begin r_sent <= 1'b1; perf_misses <= perf_misses + 1; end
            if (reread) begin r_way <= hway; mru[idx] <= hway; end
            if (fill) begin
                val_a[idx][rr[idx]] <= 1'b1;
                mru[idx] <= rr[idx];
                rr[idx]  <= (WAYS > 1) ? WAY_W'((int'(rr[idx]) + 1) % WAYS) : '0;
            end
            if (req_ready) begin
                r_valid <= req_valid;
                r_sent  <= 1'b0;
                if (req_valid) begin r_addr <= req_addr; r_meta <= req_meta; r_way <= mru[qix]; end
                else if (inval) for (int s = 0; s < SETS; s++) val_a[s] <= '0;
            end
        end
    end
endmodule
