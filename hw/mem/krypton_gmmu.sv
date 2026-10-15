`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_gmmu
 * @brief MMU da GPU: traduz endereços virtuais de 32 bits da GPU para físicos
 *        de 64 bits na fronteira L2 -> AXI.
 *
 *  - Desabilitada: PA = mem_base + VA.
 *  - Habilitada: tabelas no formato Sv39 (PTE de 8 B, 3 níveis, páginas de
 *    4 KB e superpáginas de 2 MB/1 GB) montadas pelo driver; o VA de 32 bits é
 *    estendido com zeros. TLB totalmente associativa com substituição round-robin.
 *  - Leitura exige R, escrita exige W; PTE inválido/mal formado => falta.
 *    Na falta a tradução não é concluída: a GPU para e sinaliza 'fault' (o
 *    driver lê MMU_FAULT_* e faz reset por software).
 *  - As leituras de PTE usam um cliente físico do controlador AXI (pte_*),
 *    com endereço relativo a mem_base (tabelas nos primeiros 4 GB).
 */
module krypton_gmmu #(
    parameter int TLB_N = 16
)(
    input  wire          clk,
    input  wire          rst_n,

    input  wire          cfg_enable,
    input  wire  [63:0]  cfg_root,       // endereço físico da tabela raiz
    input  wire  [63:0]  cfg_mem_base,
    input  wire          cfg_flush,      // invalida a TLB

    input  wire          xlat_req,
    input  wire  [31:0]  xlat_va,
    input  wire          xlat_write,
    output logic         xlat_ok,
    output logic [63:0]  xlat_pa,

    output logic         pte_rd_valid,
    input  wire          pte_rd_ready,
    output logic [31:0]  pte_rd_addr,
    input  wire          pte_rsp_valid,
    input  wire  [511:0] pte_rsp_data,

    output logic         fault,
    output logic [31:0]  fault_va,
    output logic [3:0]   fault_cause,    // 1 PTE inválido, 2 sem leitura, 3 sem escrita, 4 desalinhado
    output logic [31:0]  perf_tlb_miss
);
    localparam int TW = $clog2(TLB_N);

    logic [TLB_N-1:0] t_v, t_r, t_w;
    logic [19:0]      t_vpn  [TLB_N];
    logic [43:0]      t_ppn  [TLB_N];
    logic [1:0]       t_lvl  [TLB_N];    // 0 = 4 KB, 1 = 2 MB, 2 = 1 GB
    logic [TW-1:0]    t_rr;

    // ---------------- consulta ----------------
    logic          hit, perm;
    logic [63:0]   hpa;
    always_comb begin
        hit = 1'b0; perm = 1'b0; hpa = '0;
        for (int i = 0; i < TLB_N; i++) begin
            logic m;
            case (t_lvl[i])
                2'd0:    m = t_vpn[i] == xlat_va[31:12];
                2'd1:    m = t_vpn[i][19:9] == xlat_va[31:21];
                default: m = t_vpn[i][19:18] == xlat_va[31:30];
            endcase
            if (t_v[i] && m && !hit) begin
                hit  = 1'b1;
                perm = xlat_write ? t_w[i] : t_r[i];
                case (t_lvl[i])
                    2'd0:    hpa = {t_ppn[i], xlat_va[11:0]};
                    2'd1:    hpa = {t_ppn[i][43:9], xlat_va[20:0]};
                    default: hpa = {t_ppn[i][43:18], xlat_va[29:0]};
                endcase
            end
        end
    end

    assign xlat_ok = !cfg_enable || (hit && perm && !fault);
    assign xlat_pa = cfg_enable ? hpa : (cfg_mem_base + {32'b0, xlat_va});

    // ---------------- page table walker ----------------
    typedef enum logic [1:0] { P_IDLE, P_REQ, P_WAIT } pst_t;
    pst_t        ps;
    logic [1:0]  lvl;
    logic [63:0] pt_a;        // endereço físico do PTE corrente
    logic [31:0] w_va;
    logic        w_wr;

    wire  [8:0]  vpn_i = (lvl == 2) ? {7'b0, w_va[31:30]} : (lvl == 1) ? w_va[29:21] : w_va[20:12];
    wire  [63:0] pte_pa = pt_a + {52'b0, vpn_i, 3'b0};
    wire  [63:0] rel    = pte_pa - cfg_mem_base;
    assign pte_rd_valid = (ps == P_REQ);
    assign pte_rd_addr  = {rel[31:6], 6'b0};
    wire  [63:0] pte    = pte_rsp_data[pte_pa[5:3] * 64 +: 64];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            t_v <= '0; t_rr <= '0; ps <= P_IDLE; fault <= 1'b0; fault_va <= '0; fault_cause <= '0;
            perf_tlb_miss <= '0;
        end else begin
            if (cfg_flush) t_v <= '0;
            case (ps)
                P_IDLE: if (cfg_enable && xlat_req && !hit && !fault) begin
                    ps <= P_REQ; lvl <= 2'd2; pt_a <= cfg_root; w_va <= xlat_va; w_wr <= xlat_write;
                    perf_tlb_miss <= perf_tlb_miss + 1;
                end else if (cfg_enable && xlat_req && hit && !perm && !fault) begin
                    fault <= 1'b1; fault_va <= xlat_va; fault_cause <= xlat_write ? 4'd3 : 4'd2;
                end
                P_REQ: if (pte_rd_ready) ps <= P_WAIT;
                P_WAIT: if (pte_rsp_valid) begin
                    if (!pte[0] || (!pte[1] && pte[2])) begin
                        fault <= 1'b1; fault_va <= w_va; fault_cause <= 4'd1; ps <= P_IDLE;
                    end else if (pte[1] || pte[3]) begin
                        // folha
                        if ((lvl == 2 && pte[27:10] != 0) || (lvl == 1 && pte[18:10] != 0)) begin
                            fault <= 1'b1; fault_va <= w_va; fault_cause <= 4'd4;
                        end else begin
                            t_v[t_rr]   <= 1'b1;
                            t_r[t_rr]   <= pte[1];
                            t_w[t_rr]   <= pte[2];
                            t_vpn[t_rr] <= w_va[31:12];
                            t_ppn[t_rr] <= pte[53:10];
                            t_lvl[t_rr] <= lvl;
                            t_rr <= t_rr + 1'b1;
                        end
                        ps <= P_IDLE;
                    end else if (lvl == 0) begin
                        fault <= 1'b1; fault_va <= w_va; fault_cause <= 4'd1; ps <= P_IDLE;
                    end else begin
                        pt_a <= {8'b0, pte[53:10], 12'b0};
                        lvl  <= lvl - 1'b1;
                        ps   <= P_REQ;
                    end
                end
                default: ps <= P_IDLE;
            endcase
        end
    end

endmodule
