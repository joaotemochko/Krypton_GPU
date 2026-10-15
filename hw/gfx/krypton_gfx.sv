`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_gfx
 * @brief Frontend gráfico global: binner de triângulos em tiles e alocador de tiles.
 *
 *  DRAW:
 *   1. lê o descritor do render target (64 B);
 *   2. binning: para cada registro de triângulo (em ordem), calcula o retângulo
 *      envolvente em tiles e anexa o índice à lista de cada tile. A lista é uma
 *      cadeia de chunks de 64 B (15 índices + ponteiro para o próximo chunk); o
 *      primeiro chunk do tile t fica em bin_base + t*64, os demais são alocados
 *      sequencialmente depois deles. Contador e chunk corrente de cada tile
 *      ficam on-chip;
 *   3. rasterização: os SMs pedem tiles; cada concessão leva o id e o número de
 *      triângulos do tile. Termina quando todos os tiles foram entregues e
 *      todos os SMs ficaram ociosos.
 */
module krypton_gfx
    import krypton_pkg::*;
#(
    parameter int NC        = 4,
    parameter int TILE      = 32,
    parameter int MAX_TILES = 4096
)(
    input  wire              clk,
    input  wire              rst_n,

    input  wire              draw_start,
    input  wire  [31:0]      draw_args [7],   // tri_base, tri_count, rt_desc, fs_pc, fs_args, bin_pool, pool_size
    output logic             draw_binned,
    output logic             gfx_idle,
    output gfx_cfg_t         cfg,

    input  wire  [NC-1:0]    tile_req,
    output logic [NC-1:0]    tile_gnt,
    output logic [15:0]      tile_id,
    output logic [15:0]      tile_cnt,
    output logic             tile_none,
    input  wire  [NC-1:0]    sm_idle,

    output logic             mreq_valid,
    input  wire              mreq_ready,
    output mreq_t            mreq,
    input  wire              mrsp_valid,
    input  mrsp_t            mrsp,

    output logic [31:0]      perf_tris,
    output logic [31:0]      perf_bins,
    output logic             overflow
);
    localparam int TW  = $clog2(MAX_TILES);
    localparam int TSH = $clog2(TILE);
    localparam int CW  = (NC > 1) ? $clog2(NC) : 1;

    typedef enum logic [3:0] {
        G_IDLE, G_RTD_REQ, G_RTD_WAIT, G_INIT, G_TRI_REQ, G_TRI_WAIT, G_TILES, G_LINK, G_APPEND,
        G_ACKS, G_RASTER
    } gst_t;
    gst_t st;

    logic [15:0]   cnt  [MAX_TILES];
    logic [31:0]   cur  [MAX_TILES];

    logic [31:0]   tri_count, tri_i, rt_desc, pool_end, alloc;
    logic [TW:0]   ntiles, init_i;
    logic [511:0]  tline;
    logic [15:0]   tx0, tx1, ty0, ty1, tx, ty;
    logic [15:0]   outst;          // escritas sem confirmação
    logic [TW:0]   next_tile;
    logic [CW-1:0] rr;
    logic          linked;         // chunk novo já encadeado para este append

    // ---------------- retângulo envolvente do triângulo ----------------
    function automatic logic signed [31:0] w(input int i); return $signed(tline[i*32 +: 32]); endfunction
    logic signed [31:0] mnx, mxx, mny, mxy;
    logic               t_skip;
    always_comb begin
        logic signed [31:0] x0, y0, x1, y1, x2, y2;
        x0 = w(0); y0 = w(1); x1 = w(2); y1 = w(3); x2 = w(4); y2 = w(5);
        mnx = (x0 < x1) ? x0 : x1; mnx = (x2 < mnx) ? x2 : mnx;
        mxx = (x0 > x1) ? x0 : x1; mxx = (x2 > mxx) ? x2 : mxx;
        mny = (y0 < y1) ? y0 : y1; mny = (y2 < mny) ? y2 : mny;
        mxy = (y0 > y1) ? y0 : y1; mxy = (y2 > mxy) ? y2 : mxy;
        // em pixels (conservador)
        mnx = mnx >>> 8; mxx = mxx >>> 8; mny = mny >>> 8; mxy = mxy >>> 8;
        t_skip = tline[10*32 + 16] ||
                 mxx < 0 || mxy < 0 || mnx >= $signed({16'b0, cfg.width}) || mny >= $signed({16'b0, cfg.height});
        if (mnx < 0) mnx = 0;
        if (mny < 0) mny = 0;
        if (mxx >= $signed({16'b0, cfg.width}))  mxx = $signed({16'b0, cfg.width}) - 1;
        if (mxy >= $signed({16'b0, cfg.height})) mxy = $signed({16'b0, cfg.height}) - 1;
    end

    wire [TW:0]  t_lin  = (TW+1)'(32'(ty) * 32'(cfg.tiles_x) + 32'(tx));
    wire [TW-1:0] t_idx = t_lin[TW-1:0];
    wire [15:0]  c_cnt  = cnt[t_idx];
    wire [3:0]   slot   = 4'(c_cnt % 15);
    wire         need_link = (slot == 0) && (c_cnt != 0);

    // ---------------- memória ----------------
    always_comb begin
        mreq_valid = 1'b0;
        mreq = '0;
        case (st)
            G_RTD_REQ: begin mreq_valid = 1'b1; mreq.addr = {rt_desc[31:6], 6'b0}; mreq.tag = 12'd1; end
            G_TRI_REQ: begin mreq_valid = 1'b1; mreq.addr = cfg.tri_base + (tri_i << 6); mreq.tag = 12'd1; end
            G_LINK: begin
                // grava o ponteiro do próximo chunk na palavra 15 do chunk atual
                mreq_valid = (alloc + 64 <= pool_end); mreq.we = 1'b1; mreq.addr = cur[t_idx];
                mreq.wdata[15*32 +: 32] = alloc; mreq.wmask[60 +: 4] = 4'hF;
            end
            G_APPEND: begin
                mreq_valid = 1'b1; mreq.we = 1'b1;
                mreq.addr = cur[t_idx];
                mreq.wdata[slot*32 +: 32] = tri_i;
                mreq.wmask[slot*4 +: 4] = 4'hF;
            end
            default: ;
        endcase
    end

    // ---------------- alocação de tiles ----------------
    logic          g_any;
    logic [CW-1:0] g_sel;
    always_comb begin
        g_any = 1'b0; g_sel = '0;
        for (int i = 1; i <= NC; i++) begin
            int k;
            k = (int'(rr) + i) % NC;
            if (!g_any && tile_req[k]) begin g_any = 1'b1; g_sel = CW'(k); end
        end
        tile_gnt = '0;
        if (st == G_RASTER && g_any) tile_gnt[g_sel] = 1'b1;
        tile_id   = 16'(next_tile);
        tile_cnt  = cnt[next_tile[TW-1:0]];
        tile_none = (next_tile >= ntiles);
    end

    assign draw_binned = (st == G_RASTER);
    assign gfx_idle    = (st == G_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= G_IDLE; outst <= '0; perf_tris <= '0; perf_bins <= '0; overflow <= 1'b0; rr <= '0;
            linked <= 1'b0;
        end else begin
            // confirmações das escritas
            begin
                logic inc, dec;
                inc = mreq_valid && mreq_ready && mreq.we;
                dec = mrsp_valid && !mrsp.tag[0];
                outst <= outst + (inc ? 16'd1 : 16'd0) - (dec ? 16'd1 : 16'd0);
            end
            case (st)
                G_IDLE: if (draw_start) begin
                    cfg.tri_base <= draw_args[0];
                    tri_count    <= draw_args[1];
                    rt_desc      <= draw_args[2];
                    cfg.bin_base <= draw_args[5];
                    pool_end     <= draw_args[5] + draw_args[6];
                    st <= G_RTD_REQ;
                end
                G_RTD_REQ: if (mreq_ready) st <= G_RTD_WAIT;
                G_RTD_WAIT: if (mrsp_valid && mrsp.tag[0]) begin
                    logic [15:0] wdt, hgt;
                    logic [31:0] ntx, nty;
                    wdt = mrsp.rdata[2*32 +: 16];
                    hgt = mrsp.rdata[3*32 +: 16];
                    ntx = (32'(wdt) + TILE - 1) >> TSH;
                    nty = (32'(hgt) + TILE - 1) >> TSH;
                    cfg.color_base  <= mrsp.rdata[0*32 +: 32];
                    cfg.color_pitch <= mrsp.rdata[1*32 +: 32];
                    cfg.width       <= wdt;
                    cfg.height      <= hgt;
                    cfg.depth_base  <= mrsp.rdata[4*32 +: 32];
                    cfg.depth_pitch <= mrsp.rdata[5*32 +: 32];
                    cfg.clear_color <= mrsp.rdata[6*32 +: 32];
                    cfg.clear_depth <= mrsp.rdata[7*32 +: 32];
                    cfg.flags       <= mrsp.rdata[8*32 +: 8];
                    cfg.tiles_x     <= 16'(ntx);
                    cfg.tiles_y     <= 16'(nty);
                    ntiles          <= (TW+1)'(ntx * nty);
                    alloc           <= cfg.bin_base + ((ntx * nty) << 6);
                    init_i <= '0;
                    st <= G_INIT;
                end
                G_INIT: begin
                    cnt[init_i[TW-1:0]] <= '0;
                    cur[init_i[TW-1:0]] <= cfg.bin_base + (32'(init_i) << 6);
                    init_i <= init_i + 1;
                    if (init_i + 1 >= ntiles) begin tri_i <= '0; st <= (tri_count == 0) ? G_ACKS : G_TRI_REQ; end
                end
                G_TRI_REQ: if (mreq_ready) st <= G_TRI_WAIT;
                G_TRI_WAIT: if (mrsp_valid && mrsp.tag[0]) begin
                    tline <= mrsp.rdata;
                    st <= G_TILES;
                end
                G_TILES: begin
                    perf_tris <= perf_tris + 1;
                    if (t_skip) begin
                        tri_i <= tri_i + 1;
                        st <= (tri_i + 1 == tri_count) ? G_ACKS : G_TRI_REQ;
                    end else begin
                        tx0 <= 16'(mnx >>> TSH); tx1 <= 16'(mxx >>> TSH);
                        ty0 <= 16'(mny >>> TSH); ty1 <= 16'(mxy >>> TSH);
                        tx  <= 16'(mnx >>> TSH); ty  <= 16'(mny >>> TSH);
                        st  <= G_APPEND;
                    end
                end
                G_APPEND: begin
                    if (need_link && !linked) st <= G_LINK;
                    else if (mreq_ready) begin
                        linked <= 1'b0;
                        cnt[t_idx] <= c_cnt + 1;
                        perf_bins <= perf_bins + 1;
                        if (tx == tx1) begin
                            tx <= tx0;
                            if (ty == ty1) begin
                                tri_i <= tri_i + 1;
                                st <= (tri_i + 1 == tri_count) ? G_ACKS : G_TRI_REQ;
                            end else ty <= ty + 1;
                        end else tx <= tx + 1;
                    end
                end
                G_LINK: if (alloc + 64 > pool_end) begin
                    // pool esgotado: descarta o restante deste triângulo
                    overflow <= 1'b1;
                    tri_i <= tri_i + 1;
                    st <= (tri_i + 1 == tri_count) ? G_ACKS : G_TRI_REQ;
                end else if (mreq_ready) begin
                    // novo chunk; a contagem não muda, o slot volta a 0 no chunk novo
                    cur[t_idx] <= alloc;
                    alloc  <= alloc + 64;
                    linked <= 1'b1;
                    st <= G_APPEND;
                end
                G_ACKS: if (outst == 0) begin next_tile <= '0; st <= G_RASTER; end
                G_RASTER: begin
                    if (g_any) begin
                        rr <= g_sel;
                        if (!tile_none) next_tile <= next_tile + 1;
                    end
                    if (tile_none && (&sm_idle) && !g_any) st <= G_IDLE;
                end
                default: st <= G_IDLE;
            endcase
        end
    end

endmodule
