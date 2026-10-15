`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_tmu
 * @brief Unidade de textura de um SM.
 *
 *  - KR.TEX/KR.TEXL: por lane (u, v, ponteiro do descritor) -> texel RGBA8 filtrado.
 *  - LOD automático: derivadas de u,v entre as lanes de cada quad 2x2
 *    (lane 4q = (x,y), 4q+1 = (x+1,y), 4q+2 = (x,y+1)); lod = log2(max |d|*tamanho).
 *  - Mipmap: nível 0, mais próximo ou trilinear; filtro mais próximo ou bilinear.
 *  - Wrap: repete, clamp, espelha (dimensões potência de 2).
 *  - Cache de textura própria com 4 portas de consulta: uma amostra bilinear
 *    (4 texels) por ciclo em acerto; faltas buscam uma linha por vez no L2.
 */
module krypton_tmu
    import krypton_pkg::*;
    import krypton_fp_pkg::*;
#(
    parameter int NT      = 8,
    parameter int NW      = 8,
    parameter int SIZE_KB = 8,
    parameter int WAYS    = 4
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   inval,

    input  wire                   req_valid,
    output logic                  req_ready,
    input  wire  [$clog2(NW)-1:0] req_w,
    input  wire  [5:0]            req_rd,
    input  wire  [NT-1:0]         req_mask,
    input  wire  [4:0]            req_op,
    input  wire  [NT-1:0][31:0]   req_u,
    input  wire  [NT-1:0][31:0]   req_v,
    input  wire  [NT-1:0][31:0]   req_desc,

    output logic                  rsp_valid,
    input  wire                   rsp_ready,
    output logic [$clog2(NW)-1:0] rsp_w,
    output logic [5:0]            rsp_rd,
    output logic [NT-1:0]         rsp_mask,
    output logic [NT-1:0][31:0]   rsp_data,

    output logic                  mreq_valid,
    input  wire                   mreq_ready,
    output mreq_t                 mreq,
    input  wire                   mrsp_valid,
    input  mrsp_t                 mrsp,

    output logic [31:0]           perf_samples,
    output logic                  idle
);
    localparam int LINES = SIZE_KB * 1024 / 64;
    localparam int SETS  = LINES / WAYS;
    localparam int IW    = $clog2(SETS);
    localparam int TGW   = 26 - IW;
    localparam int WW    = $clog2(WAYS);
    localparam int LW    = $clog2(NT);

    // ---------------- cache ----------------
    logic [511:0]   c_data [SETS][WAYS];
    logic [TGW-1:0] c_tag  [SETS][WAYS];
    logic [WAYS-1:0] c_val [SETS];
    logic [WW-1:0]  c_rr   [SETS];

    function automatic logic [IW-1:0] cidx(input logic [31:0] a);
        return a[6 +: IW] ^ a[6 + IW +: IW];
    endfunction
    function automatic logic [WW:0] lookup(input logic [31:0] a);
        logic [IW-1:0] i;
        i = cidx(a);
        for (int w = 0; w < WAYS; w++)
            if (c_val[i][w] && c_tag[i][w] == a[31 -: TGW]) return {1'b1, WW'(w)};
        return '0;
    endfunction
    function automatic logic [31:0] word_at(input logic [31:0] a, input logic [WW-1:0] w);
        return c_data[cidx(a)][w][a[5:2]*32 +: 32];
    endfunction

    // ---------------- estado ----------------
    typedef enum logic [2:0] { T_IDLE, T_LANE, T_MISS, T_MISSW, T_RSP } tst_t;
    tst_t                  ts;
    logic [$clog2(NW)-1:0] r_w;
    logic [5:0]            r_rd;
    logic [NT-1:0]         r_mask, pend;
    logic                  r_auto;
    logic [NT-1:0][31:0]   r_u, r_v, r_desc, res;
    logic                  phase;            // trilinear: 0 = primeiro nível
    logic [31:0]           c0;               // cor do primeiro nível
    logic [31:0]           miss_a;

    // descritor corrente
    logic        d_v;
    logic [31:0] d_addr, d_base, d_cfg;
    logic [31:0] d_off [13];

    logic [LW-1:0] ln;
    always_comb begin
        ln = '0;
        for (int l = NT - 1; l >= 0; l--) if (pend[l]) ln = LW'(l);
    end
    wire [31:0] cur_desc = r_desc[ln];
    wire        need_desc = !d_v || d_addr != {cur_desc[31:6], 6'b0};

    // ---------------- LOD ----------------
    wire [3:0] lw2 = d_cfg[3:0], lh2 = d_cfg[7:4], lmax = d_cfg[11:8];
    wire [1:0] wrap_u = d_cfg[13:12], wrap_v = d_cfg[15:14];
    wire       bil  = d_cfg[16];
    wire [1:0] mipm = d_cfg[18:17];

    function automatic logic [31:0] fabs(input logic [31:0] x); return {1'b0, x[30:0]}; endfunction
    function automatic logic [31:0] pow2f(input int e); return {1'b0, 8'(e + 127), 23'b0}; endfunction

    logic [15:0] lod_fx;     // 8.8, já recortado
    always_comb begin
        int          q;
        logic [31:0] rho, a, b, c, d;
        logic        full;
        int          e, v;
        v = 0;
        q = (int'(ln) / 4) * 4;
        full = &r_mask[q +: 4];
        lod_fx = '0;
        a = '0; b = '0; c = '0; d = '0; rho = '0; e = 0;
        if (r_auto && mipm != 0 && full && NT >= 4) begin
            a = fabs(fp_mul(fp_add(r_u[q+1], {~r_u[q][31], r_u[q][30:0]}, RM_RNE), pow2f(int'(lw2)), RM_RNE));
            b = fabs(fp_mul(fp_add(r_v[q+1], {~r_v[q][31], r_v[q][30:0]}, RM_RNE), pow2f(int'(lh2)), RM_RNE));
            c = fabs(fp_mul(fp_add(r_u[q+2], {~r_u[q][31], r_u[q][30:0]}, RM_RNE), pow2f(int'(lw2)), RM_RNE));
            d = fabs(fp_mul(fp_add(r_v[q+2], {~r_v[q][31], r_v[q][30:0]}, RM_RNE), pow2f(int'(lh2)), RM_RNE));
            rho = a;
            if (b[30:0] > rho[30:0]) rho = b;
            if (c[30:0] > rho[30:0]) rho = c;
            if (d[30:0] > rho[30:0]) rho = d;
            e = int'(rho[30:23]) - 127;
            if (rho[30:23] == 8'hFF) lod_fx = {4'b0, lmax, 8'b0};
            else if (e >= 0) begin
                v = e * 256 + int'(rho[22:15]);
                if (v > int'(lmax) * 256) v = int'(lmax) * 256;
                lod_fx = 16'(v);
            end
        end
    end

    // nível deste passo
    logic [3:0] lev;
    always_comb begin
        int r;
        lev = '0;
        r = (int'(lod_fx) + 128) >> 8;
        if (mipm == 2'd1) begin
            lev = (r > int'(lmax)) ? lmax : 4'(r);
        end else if (mipm == 2'd2) begin
            lev = 4'(lod_fx >> 8);
            if (phase && lev < lmax) lev = lev + 1;
        end else lev = '0;
    end

    // ---------------- endereços dos texels ----------------
    function automatic int wrapc(input int i, input int sz, input logic [1:0] m);
        int k;
        case (m)
            2'd1: return (i < 0) ? 0 : (i >= sz) ? sz - 1 : i;
            2'd2: begin
                k = i & (2 * sz - 1);
                return (k >= sz) ? 2 * sz - 1 - k : k;
            end
            default: return i & (sz - 1);
        endcase
    endfunction

    logic [31:0] ta [4];
    logic [7:0]  fx, fy;
    always_comb begin
        int          wl, hl, lwl, lhl, x0, y0, x1, y1;
        logic [31:0] su, sv;
        logic [31:0] u, v;
        u = r_u[ln]; v = r_v[ln];
        lwl = (int'(lw2) > int'(lev)) ? int'(lw2) - int'(lev) : 0;
        lhl = (int'(lh2) > int'(lev)) ? int'(lh2) - int'(lev) : 0;
        wl = 1 << lwl; hl = 1 << lhl;
        if (bil) begin
            // floor(u*w*256 - 128): parte inteira = texel, 8 bits de fração
            su = fp_to_int(fp_fma(u, pow2f(lwl + 8), 32'hC300_0000, RM_RDN), 1'b1, RM_RDN);
            sv = fp_to_int(fp_fma(v, pow2f(lhl + 8), 32'hC300_0000, RM_RDN), 1'b1, RM_RDN);
        end else begin
            su = fp_to_int(fp_mul(u, pow2f(lwl + 8), RM_RDN), 1'b1, RM_RDN);
            sv = fp_to_int(fp_mul(v, pow2f(lhl + 8), RM_RDN), 1'b1, RM_RDN);
        end
        x0 = int'($signed(su) >>> 8); y0 = int'($signed(sv) >>> 8);
        fx = bil ? su[7:0] : 8'd0;
        fy = bil ? sv[7:0] : 8'd0;
        x1 = wrapc(x0 + 1, wl, wrap_u); y1 = wrapc(y0 + 1, hl, wrap_v);
        x0 = wrapc(x0, wl, wrap_u);     y0 = wrapc(y0, hl, wrap_v);
        ta[0] = d_base + d_off[lev] + 32'((y0 * wl + x0) * 4);
        ta[1] = d_base + d_off[lev] + 32'((y0 * wl + x1) * 4);
        ta[2] = d_base + d_off[lev] + 32'((y1 * wl + x0) * 4);
        ta[3] = d_base + d_off[lev] + 32'((y1 * wl + x1) * 4);
    end

    logic [3:0]    th;
    logic [WW-1:0] tw [4];
    logic [31:0]   tx [4];
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            logic [WW:0] r;
            r = lookup(ta[i]);
            th[i] = r[WW]; tw[i] = r[WW-1:0];
            tx[i] = word_at(ta[i], tw[i]);
        end
    end
    logic [WW:0] dl;
    assign dl = lookup(cur_desc);

    function automatic logic [31:0] lerp4(input logic [31:0] a, input logic [31:0] b, input logic [7:0] f);
        logic [31:0] o;
        for (int c = 0; c < 4; c++)
            o[c*8 +: 8] = 8'((16'(a[c*8 +: 8]) * (16'd256 - 16'(f)) + 16'(b[c*8 +: 8]) * 16'(f) + 16'd128) >> 8);
        return o;
    endfunction
    wire [31:0] filt = lerp4(lerp4(tx[0], tx[1], fx), lerp4(tx[2], tx[3], fx), fy);

    // ---------------- memória ----------------
    assign mreq_valid = (ts == T_MISS);
    always_comb begin
        mreq = '0;
        mreq.addr = {miss_a[31:6], 6'b0};
        mreq.tag  = 12'd1;
    end

    assign req_ready = (ts == T_IDLE);
    assign idle      = (ts == T_IDLE);
    assign rsp_valid = (ts == T_RSP);
    assign rsp_w = r_w; assign rsp_rd = r_rd; assign rsp_mask = r_mask; assign rsp_data = res;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ts <= T_IDLE; d_v <= 1'b0; perf_samples <= '0; phase <= 1'b0;
            for (int s = 0; s < SETS; s++) begin c_val[s] <= '0; c_rr[s] <= '0; end
        end else begin
            if (inval) begin
                d_v <= 1'b0;
                for (int s = 0; s < SETS; s++) c_val[s] <= '0;
            end
            case (ts)
                T_IDLE: if (req_valid) begin
                    r_w <= req_w; r_rd <= req_rd; r_mask <= req_mask; pend <= req_mask;
                    r_auto <= (req_op == TEX_AUTO);
                    r_u <= req_u; r_v <= req_v; r_desc <= req_desc; res <= '0;
                    phase <= 1'b0;
                    ts <= (req_mask == 0) ? T_RSP : T_LANE;
                end
                T_LANE: begin
                    if (pend == 0) ts <= T_RSP;
                    else if (need_desc) begin
                        if (dl[WW]) begin
                            logic [511:0] ln_d;
                            ln_d = c_data[cidx(cur_desc)][dl[WW-1:0]];
                            d_v <= 1'b1; d_addr <= {cur_desc[31:6], 6'b0};
                            d_base <= ln_d[31:0]; d_cfg <= ln_d[63:32];
                            for (int i = 0; i < 13; i++) d_off[i] <= ln_d[(i+2)*32 +: 32];
                        end else begin
                            miss_a <= cur_desc; ts <= T_MISS;
                        end
                    end else if (&th) begin
                        if (mipm == 2'd2 && !phase && lod_fx[7:0] != 0 && (lod_fx >> 8) < lmax) begin
                            c0 <= filt; phase <= 1'b1;
                        end else begin
                            res[ln]  <= (mipm == 2'd2 && phase) ? lerp4(c0, filt, lod_fx[7:0]) : filt;
                            pend[ln] <= 1'b0;
                            phase    <= 1'b0;
                            perf_samples <= perf_samples + 1;
                        end
                    end else begin
                        for (int i = 3; i >= 0; i--) if (!th[i]) miss_a <= ta[i];
                        ts <= T_MISS;
                    end
                end
                T_MISS: if (mreq_ready) ts <= T_MISSW;
                T_MISSW: if (mrsp_valid) begin
                    logic [IW-1:0] i;
                    i = cidx(miss_a);
                    c_data[i][c_rr[i]] <= mrsp.rdata;
                    c_tag[i][c_rr[i]]  <= miss_a[31 -: TGW];
                    c_val[i][c_rr[i]]  <= 1'b1;
                    c_rr[i] <= c_rr[i] + 1'b1;
                    ts <= T_LANE;
                end
                T_RSP: if (rsp_ready) ts <= T_IDLE;
                default: ts <= T_IDLE;
            endcase
        end
    end

endmodule
