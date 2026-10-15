`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_l1cache
 * @brief Cache L1 genérica (instruções, dados write-through ou texturas).
 *
 *  - Linhas de 64 B, associativa por conjunto (índice com hash XOR), substituição round-robin.
 *  - Leitura: acerto responde no ciclo seguinte ao aceite; falta bloqueia até
 *    o preenchimento (uma falta por vez).
 *  - Escrita (WRITABLE=1): write-through; atualiza a linha se presente e aloca
 *    apenas quando o store cobre a linha inteira. Não gera resposta ao cliente; 'wr_pending' conta escritas
 *    ainda não confirmadas pelo L2 (usado por FENCE e fim de job).
 *  - AMO: invalida a linha e executa no L2; responde o valor antigo.
 *  - INVAL: invalida a cache inteira em 1 ciclo.
 *  - 'meta' acompanha a requisição até a resposta.
 */
module krypton_l1cache
    import krypton_pkg::*;
#(
    parameter int SIZE_KB  = 16,
    parameter int WAYS     = 4,
    parameter int META_W   = 1,
    parameter bit WRITABLE = 1
)(
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire                 req_valid,
    output logic                req_ready,
    input  wire  [1:0]          req_op,      // 0 leitura, 1 escrita, 2 AMO, 3 invalida tudo
    input  wire  [31:0]         req_addr,
    input  wire  [511:0]        req_wdata,
    input  wire  [63:0]         req_wmask,
    input  amo_op_t             req_amo_op,
    input  wire  [META_W-1:0]   req_meta,

    output logic                rsp_valid,
    output logic [511:0]        rsp_data,
    output logic [META_W-1:0]   rsp_meta,

    output logic                wr_pending,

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
    localparam int TAG_W_ = 32 - 6 - IDX_W;
    localparam int WAY_W = (WAYS > 1) ? $clog2(WAYS) : 1;

    logic [511:0]        data_a [SETS][WAYS];
    logic [TAG_W_-1:0]   tag_a  [SETS][WAYS];
    logic [WAYS-1:0]     val_a  [SETS];
    logic [WAY_W-1:0]    rr     [SETS];

    // requisição registrada
    logic               r_valid;
    logic [1:0]         r_op;
    logic [31:0]        r_addr;
    logic [511:0]       r_wdata;
    logic [63:0]        r_wmask;
    amo_op_t            r_amo;
    logic [META_W-1:0]  r_meta;
    logic               r_sent;     // falta/AMO já enviada ao L2

    logic [IDX_W-1:0]   idx;
    logic [TAG_W_-1:0]  tg;
    logic               hit;
    logic [WAY_W-1:0]   hway;
    logic               done;
    logic [15:0]        wr_cnt;

    // índice com XOR dos bits do tag: evita que estruturas com passo potência de 2
    // (ex.: pilhas dos warps, a cada 16 KB) caiam todas no mesmo conjunto
    assign idx = r_addr[6 +: IDX_W] ^ r_addr[6 + IDX_W +: IDX_W];
    assign tg  = r_addr[31 -: TAG_W_];

    always_comb begin
        hit = 1'b0; hway = '0;
        for (int w = 0; w < WAYS; w++)
            if (val_a[idx][w] && tag_a[idx][w] == tg) begin hit = 1'b1; hway = WAY_W'(w); end
    end

    // resposta de leitura/AMO vinda do L2
    logic rd_rsp;
    assign rd_rsp = mrsp_valid && mrsp.tag[0];

    always_comb begin
        done       = 1'b0;
        rsp_valid  = 1'b0;
        rsp_data   = data_a[idx][hway];
        rsp_meta   = r_meta;
        mreq_valid = 1'b0;
        mreq       = '0;
        mreq.addr  = {r_addr[31:6], 6'b0};
        mreq.tag   = '0;
        if (r_valid) begin
            case (r_op)
                2'd0: begin
                    if (hit) begin
                        rsp_valid = 1'b1; done = 1'b1;
                    end else if (!r_sent) begin
                        mreq_valid = 1'b1;
                        mreq.tag   = TAG_W'(1);
                    end else if (rd_rsp) begin
                        rsp_valid = 1'b1; rsp_data = mrsp.rdata; done = 1'b1;
                    end
                end
                2'd1: begin
                    mreq_valid = 1'b1;
                    mreq.we    = 1'b1;
                    mreq.wdata = r_wdata;
                    mreq.wmask = r_wmask;
                    done       = mreq_ready;
                end
                2'd2: begin
                    if (!r_sent) begin
                        mreq_valid  = 1'b1;
                        mreq.amo    = 1'b1;
                        mreq.amo_op = r_amo;
                        mreq.addr   = {r_addr[31:2], 2'b0};
                        mreq.wdata  = r_wdata;
                        mreq.tag    = TAG_W'(1);
                    end else if (rd_rsp) begin
                        rsp_valid = 1'b1; rsp_data = mrsp.rdata; done = 1'b1;
                    end
                end
                default: done = 1'b1;
            endcase
        end
    end

    assign req_ready  = !r_valid || done;
    assign wr_pending = (wr_cnt != 0);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_valid <= 1'b0;
            r_sent  <= 1'b0;
            wr_cnt  <= '0;
            perf_hits <= '0;
            perf_misses <= '0;
            for (int s = 0; s < SETS; s++) begin val_a[s] <= '0; rr[s] <= '0; end
        end else begin
            // contador de escritas pendentes
            if (r_valid && r_op == 2'd1 && done) begin
                if (!(mrsp_valid && !mrsp.tag[0])) wr_cnt <= wr_cnt + 1;
            end else if (mrsp_valid && !mrsp.tag[0]) begin
                wr_cnt <= wr_cnt - 1;
            end

            if (r_valid) begin
                case (r_op)
                    2'd0: begin
                        if (hit) perf_hits <= perf_hits + 1;
                        if (!hit && !r_sent && mreq_ready) begin
                            r_sent <= 1'b1;
                            perf_misses <= perf_misses + 1;
                        end
                        if (!hit && r_sent && rd_rsp) begin
                            data_a[idx][rr[idx]] <= mrsp.rdata;
                            tag_a[idx][rr[idx]]  <= tg;
                            val_a[idx][rr[idx]]  <= 1'b1;
                            rr[idx] <= (WAYS > 1) ? WAY_W'((int'(rr[idx]) + 1) % WAYS) : '0;
                        end
                    end
                    2'd1: if (WRITABLE && done) begin
                        if (hit) begin
                            for (int b = 0; b < 64; b++)
                                if (r_wmask[b]) data_a[idx][hway][b*8 +: 8] <= r_wdata[b*8 +: 8];
                        end else if (r_wmask == 64'hFFFF_FFFF_FFFF_FFFF) begin
                            // store de linha inteira (ex.: pilha entrelaçada de um warp): aloca
                            data_a[idx][rr[idx]] <= r_wdata;
                            tag_a[idx][rr[idx]]  <= tg;
                            val_a[idx][rr[idx]]  <= 1'b1;
                            rr[idx] <= (WAYS > 1) ? WAY_W'((int'(rr[idx]) + 1) % WAYS) : '0;
                        end
                    end
                    2'd2: begin
                        if (!r_sent) begin
                            if (hit) val_a[idx][hway] <= 1'b0;
                            if (mreq_ready) r_sent <= 1'b1;
                        end
                    end
                    2'd3: for (int s = 0; s < SETS; s++) val_a[s] <= '0;
                endcase
            end

            if (req_ready) begin
                r_valid <= req_valid;
                r_sent  <= 1'b0;
                if (req_valid) begin
                    r_op    <= req_op;
                    r_addr  <= req_addr;
                    r_wdata <= req_wdata;
                    r_wmask <= req_wmask;
                    r_amo   <= req_amo_op;
                    r_meta  <= req_meta;
                end
            end
        end
    end

endmodule
