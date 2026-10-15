`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_lsu
 * @brief Unidade de load/store do núcleo Krypton.
 *
 *  - Uma instrução de memória por vez, em ordem (garante RAW/WAR/WAW entre warps
 *    do mesmo núcleo).
 *  - Coalescência: as lanes ativas são agrupadas por linha de 64 B; cada grupo
 *    vira um único acesso à D$ (ou à memória compartilhada).
 *  - Janela LOCAL (pilha): o endereço por thread é remapeado de forma que a mesma
 *    palavra da pilha de todas as lanes de um warp fique contígua
 *    (fis = base + warp_hw*NT*2^stk + (off/4)*NT*4 + lane*4 + off%4).
 *  - Janela SMEM: memória compartilhada on-chip (1 linha por ciclo).
 *  - AMO: uma lane por vez, executadas no L2.
 *  - FENCE: espera as escritas pendentes e invalida a D$.
 */
module krypton_lsu
    import krypton_pkg::*;
#(
    parameter int NT      = 8,
    parameter int NW      = 8,
    parameter int SMEM_KB = 16,
    parameter int CORE_ID = 0
)(
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire  [31:0]          cfg_local_base,
    input  wire  [4:0]           cfg_stack_log2,

    input  wire                  in_valid,
    output logic                 in_ready,
    input  wire  [$clog2(NW)-1:0] in_w,
    input  wire  [NT-1:0]        in_mask,
    input  wire  [4:0]           in_op,
    input  amo_op_t              in_amo,
    input  wire  [5:0]           in_rd,
    input  wire                  in_wb,
    input  wire  [NT-1:0][31:0]  in_base,
    input  wire  [31:0]          in_imm,
    input  wire  [NT-1:0][31:0]  in_wdata,

    output logic                 out_valid,
    input  wire                  out_ready,
    output logic [$clog2(NW)-1:0] out_w,
    output logic [NT-1:0]        out_mask,
    output logic [5:0]           out_rd,
    output logic                 out_wb,
    output logic [NT-1:0][31:0]  out_data,

    // D$
    output logic                 dc_req_valid,
    input  wire                  dc_req_ready,
    output logic [1:0]           dc_req_op,
    output logic [31:0]          dc_req_addr,
    output logic [511:0]         dc_req_wdata,
    output logic [63:0]          dc_req_wmask,
    output amo_op_t              dc_req_amo,
    input  wire                  dc_rsp_valid,
    input  wire  [511:0]         dc_rsp_data,
    input  wire                  dc_wr_pending,

    output logic                 busy
);
    localparam int WID_W   = $clog2(NW);
    localparam int LNT     = $clog2(NT);
    localparam int SM_LINES = SMEM_KB * 1024 / 64;
    localparam int SM_IDX  = $clog2(SM_LINES);

    typedef enum logic [2:0] { S_IDLE, S_PROC, S_WAIT, S_FENCE, S_INV, S_OUT } state_t;
    state_t state;

    logic [511:0] smem [SM_LINES];

    logic [WID_W-1:0]     r_w;
    logic [NT-1:0]        r_mask, pend;
    logic [4:0]           r_op;
    amo_op_t              r_amo;
    logic [5:0]           r_rd;
    logic                 r_wb;
    logic [NT-1:0][31:0]  r_addr;     // endereço efetivo (após remapeamento local)
    logic [NT-1:0]        r_sm;       // lane acessa SMEM
    logic [NT-1:0][31:0]  r_wdata;
    logic [NT-1:0][31:0]  res;

    wire        is_store = r_op[3];
    wire        is_amo   = r_op[4];
    wire        is_uns   = r_op[2];
    wire [1:0]  sz       = r_op[1:0];

    // ---------------------------------------------------------------------
    // Cálculo de endereços na entrada
    // ---------------------------------------------------------------------
    logic [NT-1:0][31:0] eff;
    logic [NT-1:0]       esm;
    always_comb begin
        for (int l = 0; l < NT; l++) begin
            logic [31:0] va, off, hw;
            va = in_base[l] + in_imm;
            off = '0; hw = '0;
            esm[l] = (va[31:24] == SMEM_BASE[31:24]);
            if (va[31:24] == LOCAL_BASE[31:24]) begin
                off = va - LOCAL_BASE;
                hw  = CORE_ID * NW + 32'(in_w);
                eff[l] = cfg_local_base + ((hw << (cfg_stack_log2 + LNT)))
                       + ((off >> 2) << (LNT + 2)) + (32'(l) << 2) + {30'b0, off[1:0]};
            end else begin
                eff[l] = va;
            end
        end
    end

    // ---------------------------------------------------------------------
    // Grupo atual: líder = menor lane pendente; grupo = mesma linha/espaço
    // ---------------------------------------------------------------------
    logic [NT-1:0] grp;
    logic [31:0]   laddr;
    logic          lsm;
    logic          has_pend;
    always_comb begin
        int ld;
        ld = 0;
        has_pend = |pend;
        for (int l = NT - 1; l >= 0; l--) if (pend[l]) ld = l;
        laddr = r_addr[ld];
        lsm   = r_sm[ld];
        for (int l = 0; l < NT; l++)
            grp[l] = pend[l] && (r_sm[l] == lsm) && (r_addr[l][31:6] == laddr[31:6]) &&
                     (!is_amo || l == ld);
    end

    // dados de escrita do grupo combinados numa linha
    logic [511:0] gdata;
    logic [63:0]  gmask;
    always_comb begin
        gdata = '0; gmask = '0;
        for (int l = 0; l < NT; l++) begin
            if (grp[l]) begin
                logic [5:0] o;
                o = r_addr[l][5:0];
                case (sz)
                    2'd0: begin gdata[o*8 +: 8]  = r_wdata[l][7:0];  gmask[o]      = 1'b1; end
                    2'd1: begin gdata[o*8 +: 16] = r_wdata[l][15:0]; gmask[o +: 2] = 2'b11; end
                    default: begin gdata[o*8 +: 32] = r_wdata[l]; gmask[o +: 4] = 4'hF; end
                endcase
            end
        end
    end

    function automatic logic [31:0] extract(input logic [511:0] line, input logic [5:0] o,
                                            input logic [1:0] s, input logic u);
        logic [31:0] w;
        w = line[o*8 +: 32];
        case (s)
            2'd0: return u ? {24'b0, w[7:0]}  : {{24{w[7]}}, w[7:0]};
            2'd1: return u ? {16'b0, w[15:0]} : {{16{w[15]}}, w[15:0]};
            default: return w;
        endcase
    endfunction

    // ---------------------------------------------------------------------
    // Interface com a D$
    // ---------------------------------------------------------------------
    logic [SM_IDX-1:0] sm_idx;
    assign sm_idx = laddr[6 +: SM_IDX];

    // caminho rápido: load cujas lanes ativas caem todas numa só linha global é
    // enviado à D$ já no ciclo em que é aceito (sem passar por S_PROC)
    logic        fast;
    logic [31:0] fast_addr;
    always_comb begin
        int  ld;
        logic one;
        ld = 0;
        for (int l = NT - 1; l >= 0; l--) if (in_mask[l]) ld = l;
        fast_addr = eff[ld];
        one = (in_mask != 0) && (in_op[4:3] == 2'b00);
        for (int l = 0; l < NT; l++)
            if (in_mask[l] && (esm[l] || eff[l][31:6] != eff[ld][31:6])) one = 1'b0;
        fast = in_valid && in_ready && one && (state == S_IDLE || state == S_WAIT) && dc_req_ready;
    end

    always_comb begin
        dc_req_valid = 1'b0;
        dc_req_op    = 2'd0;
        dc_req_addr  = laddr;
        dc_req_wdata = gdata;
        dc_req_wmask = gmask;
        dc_req_amo   = r_amo;
        if (state == S_PROC && has_pend && !lsm) begin
            dc_req_valid = 1'b1;
            dc_req_op    = is_amo ? 2'd2 : is_store ? 2'd1 : 2'd0;
        end else if (state == S_INV) begin
            dc_req_valid = 1'b1;
            dc_req_op    = 2'd3;
        end
        if (state == S_PROC && is_amo) begin
            for (int l = 0; l < NT; l++) if (grp[l]) dc_req_wdata = {480'b0, r_wdata[l]};
        end
        if (fast) begin
            dc_req_valid = 1'b1;
            dc_req_op    = 2'd0;
            dc_req_addr  = fast_addr;
        end
    end

    // ---------------------------------------------------------------------
    // Conclusão: a instrução completa no mesmo ciclo do último grupo
    // (resposta da D$, acesso à SMEM ou store aceito) e a LSU já aceita a próxima.
    // ---------------------------------------------------------------------
    logic [NT-1:0][31:0] res_m;
    logic                fin;        // último grupo concluído neste ciclo
    logic                grp_done;   // o grupo corrente termina neste ciclo
    always_comb begin
        res_m = res;
        grp_done = 1'b0;
        if (state == S_WAIT && dc_rsp_valid) begin
            grp_done = 1'b1;
            for (int l = 0; l < NT; l++)
                if (grp[l]) res_m[l] = is_amo ? dc_rsp_data[31:0] : extract(dc_rsp_data, r_addr[l][5:0], sz, is_uns);
        end else if (state == S_PROC && has_pend && lsm) begin
            grp_done = 1'b1;
            if (!is_store)
                for (int l = 0; l < NT; l++)
                    if (grp[l]) res_m[l] = extract(smem[sm_idx], r_addr[l][5:0], sz, is_uns);
        end else if (state == S_PROC && has_pend && is_store && dc_req_ready) begin
            grp_done = 1'b1;
        end
        fin = (state == S_PROC && !has_pend) || (grp_done && (pend & ~grp) == 0);
    end

    assign out_valid = (state == S_OUT) || fin;
    wire   out_fire  = out_valid && out_ready;
    assign in_ready  = (state == S_IDLE) || out_fire;
    assign out_w     = r_w;
    assign out_mask  = r_mask;
    assign out_rd    = r_rd;
    assign out_wb    = r_wb;
    assign out_data  = res_m;
    assign busy      = (state != S_IDLE) || dc_wr_pending;

`ifndef SYNTHESIS
    logic [31:0] pf_ins, pf_grp, pf_reqwait, pf_rspwait, pf_outwait, pf_st, pf_locwait;
    always_ff @(posedge clk) begin
        if (!rst_n) begin pf_locwait <= 0; pf_ins <= 0; pf_grp <= 0; pf_reqwait <= 0; pf_rspwait <= 0; pf_outwait <= 0; pf_st <= 0; end
        else begin
            if (in_valid && in_ready) begin pf_ins <= pf_ins + 1; if (in_op[3]) pf_st <= pf_st + 1; end
            if (grp_done) pf_grp <= pf_grp + 1;
            if (state == S_PROC && has_pend && !lsm && !dc_req_ready) pf_reqwait <= pf_reqwait + 1;
            if (state == S_WAIT && !dc_rsp_valid) pf_rspwait <= pf_rspwait + 1;
            if (state == S_WAIT && !dc_rsp_valid && laddr >= cfg_local_base && laddr < cfg_local_base + 32'h0100_0000)
                pf_locwait <= pf_locwait + 1;
            if (out_valid && !out_ready) pf_outwait <= pf_outwait + 1;
        end
    end
    final if ($test$plusargs("krperf"))
        $display("perf lsu%0d: instr=%0d stores=%0d grupos=%0d espera_req=%0d espera_rsp=%0d (pilha %0d) espera_wb=%0d",
                 CORE_ID, pf_ins, pf_st, pf_grp, pf_reqwait, pf_rspwait, pf_locwait, pf_outwait);
`endif

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            pend  <= '0;
        end else begin
            // efeitos do grupo corrente
            if (state == S_PROC && has_pend && lsm && is_store)
                for (int b = 0; b < 64; b++)
                    if (gmask[b]) smem[sm_idx][b*8 +: 8] <= gdata[b*8 +: 8];
            if (grp_done) begin
                pend <= pend & ~grp;
                res  <= res_m;
            end
            case (state)
                S_PROC: begin
                    if (fin) state <= out_fire ? S_IDLE : S_OUT;
                    else if (grp_done) state <= S_PROC;
                    else if (has_pend && !lsm && !is_store && dc_req_ready) state <= S_WAIT;
                end
                S_WAIT: if (dc_rsp_valid) state <= fin ? (out_fire ? S_IDLE : S_OUT) : S_PROC;
                S_FENCE: if (!dc_wr_pending) state <= S_INV;
                S_INV: if (dc_req_ready) state <= S_OUT;
                S_OUT: if (out_ready) state <= S_IDLE;
                default: ;
            endcase
            // nova instrução (no ocioso ou no mesmo ciclo em que a anterior sai)
            if (in_valid && in_ready) begin
                r_w <= in_w; r_mask <= in_mask; r_op <= in_op; r_amo <= in_amo;
                r_rd <= in_rd; r_wb <= in_wb; r_addr <= eff; r_sm <= esm;
                r_wdata <= in_wdata; pend <= in_mask; res <= '0;
                state <= (in_op == LSU_FENCE) ? S_FENCE : fast ? S_WAIT : S_PROC;
            end
        end
    end

endmodule
