`timescale 1ns/1ps
`default_nettype none

/**
 * @module krypton_axi_mem
 * @brief Mestre AXI4 da GPU: agrega NC clientes de linha (bancos do L2, CP, PTW).
 *
 *  - Leituras: AR com ARID = {cliente, id do cliente}; várias transações em voo;
 *    dados (inclusive intercalados entre IDs) são montados por ARID.
 *  - Escritas: um burst de linha por vez no canal W (sem intercalação),
 *    várias em voo; AWID = cliente, logo as confirmações (B) chegam em ordem
 *    por cliente.
 *  - Um burst = 64 B = 512/DW batidas INCR.
 *  - Endereço físico = tradução (porta 'xlat_*', GMMU ou deslocamento fixo).
 */
module krypton_axi_mem
    import krypton_pkg::*;
#(
    parameter int NC     = 5,      // clientes
    parameter int IDW    = 3,      // bits de id por cliente
    parameter int DW     = 128,    // largura de dados AXI
    parameter int AXI_ID_W = 8
)(
    input  wire                 clk,
    input  wire                 rst_n,

    // clientes
    input  wire  [NC-1:0]       rd_valid,
    output logic [NC-1:0]       rd_ready,
    input  wire  [31:0]         rd_addr [NC],
    input  wire  [IDW-1:0]      rd_id   [NC],
    input  wire  [NC-1:0]       rd_phys,          // endereço já é físico (PTW)
    output logic [NC-1:0]       rsp_valid,
    input  wire  [NC-1:0]       rsp_ready,
    output logic [IDW-1:0]      rsp_id,
    output logic [511:0]        rsp_data,
    output logic                rsp_err,

    input  wire  [NC-1:0]       wr_valid,
    output logic [NC-1:0]       wr_ready,
    input  wire  [31:0]         wr_addr [NC],
    input  wire  [511:0]        wr_data [NC],
    input  wire  [63:0]         wr_strb [NC],
    output logic [NC-1:0]       wr_ack,

    // tradução de endereço (combinacional: GMMU/TLB ou base fixa)
    output logic [31:0]         xlat_va,
    output logic                xlat_req,
    output logic                xlat_write,
    input  wire                 xlat_ok,           // tradução disponível neste ciclo
    input  wire  [63:0]         xlat_pa,
    input  wire  [63:0]         phys_base,         // base para clientes físicos

    // AXI4 mestre
    output logic [AXI_ID_W-1:0] m_axi_awid,
    output logic [63:0]         m_axi_awaddr,
    output logic [7:0]          m_axi_awlen,
    output logic [2:0]          m_axi_awsize,
    output logic [1:0]          m_axi_awburst,
    output logic                m_axi_awlock,
    output logic [3:0]          m_axi_awcache,
    output logic [2:0]          m_axi_awprot,
    output logic [3:0]          m_axi_awqos,
    output logic                m_axi_awvalid,
    input  wire                 m_axi_awready,
    output logic [DW-1:0]       m_axi_wdata,
    output logic [DW/8-1:0]     m_axi_wstrb,
    output logic                m_axi_wlast,
    output logic                m_axi_wvalid,
    input  wire                 m_axi_wready,
    input  wire  [AXI_ID_W-1:0] m_axi_bid,
    input  wire  [1:0]          m_axi_bresp,
    input  wire                 m_axi_bvalid,
    output logic                m_axi_bready,
    output logic [AXI_ID_W-1:0] m_axi_arid,
    output logic [63:0]         m_axi_araddr,
    output logic [7:0]          m_axi_arlen,
    output logic [2:0]          m_axi_arsize,
    output logic [1:0]          m_axi_arburst,
    output logic                m_axi_arlock,
    output logic [3:0]          m_axi_arcache,
    output logic [2:0]          m_axi_arprot,
    output logic [3:0]          m_axi_arqos,
    output logic                m_axi_arvalid,
    input  wire                 m_axi_arready,
    input  wire  [AXI_ID_W-1:0] m_axi_rid,
    input  wire  [DW-1:0]       m_axi_rdata,
    input  wire  [1:0]          m_axi_rresp,
    input  wire                 m_axi_rlast,
    input  wire                 m_axi_rvalid,
    output logic                m_axi_rready,

    output logic                axi_error         // SLVERR/DECERR visto (pegajoso até reset)
);
    localparam int CW    = (NC > 1) ? $clog2(NC) : 1;
    localparam int TIDW  = CW + IDW;
    localparam int BEATS = 512 / DW;
    localparam int BTW   = (BEATS > 1) ? $clog2(BEATS) : 1;

    // =====================================================================
    // Leitura: árbitro -> tradução -> AR
    // =====================================================================
    logic [CW-1:0] rd_last, rd_sel;
    logic          rd_any;
    // clientes físicos (PTW) têm prioridade: uma falta de TLB de outro cliente só
    // se resolve quando o PTW consegue ler a tabela de páginas
    always_comb begin
        rd_any = 1'b0; rd_sel = '0;
        for (int c = 0; c < NC; c++)
            if (!rd_any && rd_valid[c] && rd_phys[c]) begin rd_any = 1'b1; rd_sel = CW'(c); end
        for (int i = 1; i <= NC; i++) begin
            int c;
            c = (int'(rd_last) + i) % NC;
            if (!rd_any && rd_valid[c]) begin rd_any = 1'b1; rd_sel = CW'(c); end
        end
    end

    // escrita: árbitro (um burst por vez)
    typedef enum logic [1:0] { W_IDLE, W_AW, W_DATA } wst_t;
    wst_t           w_st;
    logic [CW-1:0]  wr_last, wr_sel, w_cli;
    logic           wr_any;
    logic [63:0]    w_pa;
    logic [511:0]   w_buf;
    logic [63:0]    w_strb;
    logic [BTW-1:0] w_beat;
    always_comb begin
        wr_any = 1'b0; wr_sel = '0;
        for (int i = 1; i <= NC; i++) begin
            int c;
            c = (int'(wr_last) + i) % NC;
            if (!wr_any && wr_valid[c]) begin wr_any = 1'b1; wr_sel = CW'(c); end
        end
    end

    // uma única porta de tradução: escrita tem prioridade quando o canal W está livre
    wire w_try = (w_st == W_IDLE) && wr_any;
    wire r_try = rd_any && !w_try;
    assign xlat_req   = w_try || r_try;
    assign xlat_write = w_try;
    assign xlat_va    = w_try ? wr_addr[wr_sel] : rd_addr[rd_sel];
    wire   sel_phys   = w_try ? 1'b0 : rd_phys[rd_sel];
    wire   x_ok       = sel_phys ? 1'b1 : xlat_ok;
    wire [63:0] x_pa  = sel_phys ? (phys_base + {32'b0, rd_addr[rd_sel]}) : xlat_pa;

    // AR registrado
    logic ar_v;
    always_comb begin
        rd_ready = '0;
        if (r_try && x_ok && (!ar_v || m_axi_arready)) rd_ready[rd_sel] = 1'b1;
        wr_ready = '0;
        if (w_try && x_ok) wr_ready[wr_sel] = 1'b1;
    end

    assign m_axi_arvalid = ar_v;
    assign m_axi_arlen   = 8'(BEATS - 1);
    assign m_axi_arsize  = 3'($clog2(DW / 8));
    assign m_axi_arburst = 2'b01;
    assign m_axi_arlock  = 1'b0;
    assign m_axi_arcache = 4'b0011;
    assign m_axi_arprot  = 3'b000;
    assign m_axi_arqos   = 4'd0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ar_v <= 1'b0; rd_last <= '0;
        end else begin
            if (ar_v && m_axi_arready) ar_v <= 1'b0;
            if (|rd_ready) begin
                ar_v         <= 1'b1;
                m_axi_araddr <= x_pa;
                m_axi_arid   <= AXI_ID_W'({rd_sel, rd_id[rd_sel]});
                rd_last      <= rd_sel;
            end
        end
    end

    logic r_err, b_err;
    assign axi_error = r_err | b_err;

    // =====================================================================
    // R: montagem por ID
    // =====================================================================
    logic [BTW-1:0] asm_b [2**TIDW];
    logic           asm_e [2**TIDW];
    logic           ro_v;            // linha completa aguardando o cliente
    logic [TIDW-1:0] ro_tid;
    logic [511:0]   ro_d;            // SRAM: lida junto com a última batida, fica estável até a próxima
    logic           ro_e;

    assign m_axi_rready = !ro_v;
    wire [TIDW-1:0] r_tid = m_axi_rid[TIDW-1:0];
    wire            r_go  = m_axi_rvalid && m_axi_rready;
    krypton_ram_1r1w #(.DEPTH(2**TIDW), .W(512), .WE_W(DW)) u_asm (
        .clk(clk), .re(r_go && m_axi_rlast), .ra(r_tid), .rd(ro_d),
        .we(r_go ? BEATS'(1) << asm_b[r_tid] : '0), .wa(r_tid), .wd({BEATS{m_axi_rdata}}));
    wire [CW-1:0]   ro_cli = ro_tid[TIDW-1 -: CW];

    always_comb begin
        rsp_valid = '0;
        if (ro_v) rsp_valid[ro_cli] = 1'b1;
    end
    assign rsp_id   = ro_tid[IDW-1:0];
    assign rsp_data = ro_d;
    assign rsp_err  = ro_e;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ro_v <= 1'b0;
            r_err <= 1'b0;
            for (int i = 0; i < 2**TIDW; i++) begin asm_b[i] <= '0; asm_e[i] <= 1'b0; end
        end else begin
            if (ro_v && rsp_ready[ro_cli]) ro_v <= 1'b0;
            if (r_go) begin
                if (m_axi_rresp[1]) r_err <= 1'b1;
                if (m_axi_rlast) begin
                    asm_b[r_tid] <= '0;
                    asm_e[r_tid] <= 1'b0;
                    ro_v   <= 1'b1;
                    ro_tid <= r_tid;
                    ro_e   <= asm_e[r_tid] | m_axi_rresp[1];
                end else begin
                    asm_b[r_tid] <= asm_b[r_tid] + 1'b1;
                    asm_e[r_tid] <= asm_e[r_tid] | m_axi_rresp[1];
                end
            end
        end
    end

    // =====================================================================
    // Escrita: AW + W
    // =====================================================================
    assign m_axi_awvalid = (w_st == W_AW);
    assign m_axi_awid    = AXI_ID_W'(w_cli);
    assign m_axi_awaddr  = w_pa;
    assign m_axi_awlen   = 8'(BEATS - 1);
    assign m_axi_awsize  = 3'($clog2(DW / 8));
    assign m_axi_awburst = 2'b01;
    assign m_axi_awlock  = 1'b0;
    assign m_axi_awcache = 4'b0011;
    assign m_axi_awprot  = 3'b000;
    assign m_axi_awqos   = 4'd0;

    // W pode começar junto com AW (AXI permite)
    logic w_data_go;
    logic w_wdone, w_awdone;

    assign w_data_go     = (w_st == W_AW) || (w_st == W_DATA);
    assign m_axi_wvalid  = w_data_go && !w_wdone;
    assign m_axi_wdata   = w_buf[int'(w_beat) * DW +: DW];
    assign m_axi_wstrb   = w_strb[int'(w_beat) * (DW / 8) +: DW / 8];
    assign m_axi_wlast   = (w_beat == BTW'(BEATS - 1));
    assign m_axi_bready  = 1'b1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b_err <= 1'b0;
            w_st <= W_IDLE; wr_last <= '0; w_beat <= '0; w_wdone <= 1'b0; w_awdone <= 1'b0;
        end else begin
            case (w_st)
                W_IDLE: if (|wr_ready) begin
                    w_st    <= W_AW;
                    w_cli   <= wr_sel;
                    wr_last <= wr_sel;
                    w_pa    <= x_pa;
                    w_buf   <= wr_data[wr_sel];
                    w_strb  <= wr_strb[wr_sel];
                    w_beat  <= '0;
                    w_wdone <= 1'b0;
                    w_awdone <= 1'b0;
                end
                default: begin
                    logic awd, wd;
                    awd = w_awdone || (m_axi_awvalid && m_axi_awready);
                    wd  = w_wdone || (m_axi_wvalid && m_axi_wready && m_axi_wlast);
                    if (m_axi_awvalid && m_axi_awready) begin w_awdone <= 1'b1; w_st <= W_DATA; end
                    if (m_axi_wvalid && m_axi_wready) begin
                        w_beat <= w_beat + 1'b1;
                        if (m_axi_wlast) w_wdone <= 1'b1;
                    end
                    if (awd && wd) w_st <= W_IDLE;
                end
            endcase
            if (m_axi_bvalid && m_axi_bresp[1]) b_err <= 1'b1;
        end
    end

    always_comb begin
        wr_ack = '0;
        if (m_axi_bvalid) wr_ack[m_axi_bid[CW-1:0]] = 1'b1;
    end

endmodule
