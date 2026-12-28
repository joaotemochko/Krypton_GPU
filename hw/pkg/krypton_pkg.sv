`timescale 1ns/1ps
`default_nettype none

/**
 * @package krypton_pkg
 * @brief Definições globais da GPU Krypton: ISA dos núcleos de shader
 *        (RV32IMAF + extensões Krypton), decodificação, barramento de
 *        memória interno e mapa de endereços virtuais da GPU.
 */
package krypton_pkg;

    // =========================================================================
    // Barramento de memória interno (linhas de 64 B)
    //   Toda requisição recebe exatamente uma resposta (dado, valor antigo da
    //   AMO ou confirmação de escrita), na ordem em que o L2 a completa.
    // =========================================================================
    localparam int LINE_BYTES = 64;
    localparam int LINE_BITS  = 512;
    localparam int TAG_W      = 12;

    typedef enum logic [3:0] {
        AMO_SWAP = 4'd0, AMO_ADD = 4'd1, AMO_XOR = 4'd2, AMO_AND = 4'd3, AMO_OR = 4'd4,
        AMO_MIN  = 4'd5, AMO_MAX = 4'd6, AMO_MINU = 4'd7, AMO_MAXU = 4'd8,
        AMO_LR   = 4'd9, AMO_SC  = 4'd10
    } amo_op_t;

    typedef struct packed {
        logic             we;      // escrita (wdata/wmask)
        logic             amo;     // atômica de 32 bits (addr = palavra, wdata[31:0] = operando,
                                   //   wdata[47:32] = id da thread, usado por LR/SC)
        amo_op_t          amo_op;
        logic [31:0]      addr;    // endereço de byte; linha para leituras/escritas
        logic [511:0]     wdata;
        logic [63:0]      wmask;
        logic [TAG_W-1:0] tag;
    } mreq_t;

    typedef struct packed {
        logic [511:0]     rdata;
        logic [TAG_W-1:0] tag;
    } mrsp_t;

    // =========================================================================
    // Gráficos
    //
    //  Registro de triângulo (64 B, gerado pelo estágio de setup em software):
    //    w0..w5  x0,y0,x1,y1,x2,y2  int32 ponto fixo 24.8, espaço de tela (y para baixo)
    //    w6..w8  z0,z1,z2           float, [0,1]
    //    w9      inv_area           float = 1 / ((x1-x0)*(y2-y0) - (y1-y0)*(x2-x0))
    //    w10     [15:0] estado do ROP, [16] descartado (o binner ignora)
    //    w11..15 livres para o shader (atributos etc.)
    //
    //  Estado do ROP (por triângulo):
    //    [2:0] função de Z  [3] teste de Z  [4] escrita de Z  [5] blending
    //    [9:6] fator fonte  [13:10] fator destino  [14] late-Z  [15] não escreve cor
    //
    //  Descritor do render target (64 B):
    //    w0 cor base, w1 pitch da cor, w2 largura, w3 altura, w4 Z base, w5 pitch do Z,
    //    w6 cor de limpeza (RGBA8), w7 Z de limpeza (float),
    //    w8 [0] limpa cor (senão carrega) [1] limpa Z [2] grava Z [3] não grava cor
    //
    //  Descritor de textura (64 B):
    //    w0 base, w1 [3:0] log2 largura [7:4] log2 altura [11:8] níveis-1
    //                [13:12] wrap U [15:14] wrap V (0 repete, 1 clamp, 2 espelha)
    //                [16] bilinear  [18:17] mip (0 nível 0, 1 mais próximo, 2 trilinear)
    //    w2..w14 deslocamento (bytes) de cada nível de mipmap. Formato RGBA8.
    // =========================================================================
    typedef struct packed {
        logic [31:0] tri_base;
        logic [31:0] bin_base;
        logic [15:0] tiles_x;
        logic [15:0] tiles_y;
        logic [15:0] width;
        logic [15:0] height;
        logic [31:0] color_base;
        logic [31:0] color_pitch;
        logic [31:0] depth_base;
        logic [31:0] depth_pitch;
        logic [31:0] clear_color;
        logic [31:0] clear_depth;
        logic [7:0]  flags;
    } gfx_cfg_t;

    localparam int RT_CLEAR_COLOR = 0, RT_CLEAR_DEPTH = 1, RT_STORE_DEPTH = 2, RT_NO_COLOR = 3;

    // =========================================================================
    // Mapa de endereços virtuais da GPU (32 bits por thread)
    // =========================================================================
    localparam logic [31:0] SMEM_BASE  = 32'hFF00_0000;  // memória compartilhada do workgroup
    localparam logic [31:0] LOCAL_BASE = 32'hFE00_0000;  // pilha/variáveis privadas (entrelaçadas por lane)
    localparam logic [31:0] LOCAL_SIZE = 32'h0100_0000;

    // =========================================================================
    // CSRs (leitura) — faixa custom de usuário 0xCC0..0xCFF
    // =========================================================================
    localparam logic [11:0] CSR_FFLAGS   = 12'h001;
    localparam logic [11:0] CSR_FRM      = 12'h002;
    localparam logic [11:0] CSR_FCSR     = 12'h003;
    localparam logic [11:0] CSR_CYCLE    = 12'hC00;
    localparam logic [11:0] CSR_INSTRET  = 12'hC02;
    localparam logic [11:0] CSR_CYCLEH   = 12'hC80;
    localparam logic [11:0] CSR_INSTRETH = 12'hC82;
    localparam logic [11:0] CSR_TID      = 12'hCC0;  // lane dentro do warp
    localparam logic [11:0] CSR_WID      = 12'hCC1;  // warp dentro do núcleo
    localparam logic [11:0] CSR_CID      = 12'hCC2;  // núcleo
    localparam logic [11:0] CSR_NT       = 12'hCC3;  // threads por warp
    localparam logic [11:0] CSR_NW       = 12'hCC4;  // warps por núcleo
    localparam logic [11:0] CSR_NC       = 12'hCC5;  // núcleos
    localparam logic [11:0] CSR_GTID     = 12'hCC6;  // id global da thread
    localparam logic [11:0] CSR_ARGS     = 12'hCC7;  // ponteiro de argumentos do kernel
    localparam logic [11:0] CSR_GROUP    = 12'hCC8;  // id do workgroup
    localparam logic [11:0] CSR_LTID     = 12'hCC9;  // id local da thread no workgroup
    localparam logic [11:0] CSR_GSIZE    = 12'hCCA;  // threads por workgroup
    localparam logic [11:0] CSR_SMEM     = 12'hCCB;  // base da memória compartilhada do grupo
    localparam logic [11:0] CSR_STACK    = 12'hCCC;  // topo da pilha (janela local)
    localparam logic [11:0] CSR_NGROUPS  = 12'hCCD;  // número de workgroups do dispatch
    localparam logic [11:0] CSR_FRAG_L1  = 12'hCD0;  // baricêntrica 1 (float, por lane)
    localparam logic [11:0] CSR_FRAG_L2  = 12'hCD1;  // baricêntrica 2 (float, por lane)
    localparam logic [11:0] CSR_FRAG_Z   = 12'hCD2;  // profundidade interpolada (float)
    localparam logic [11:0] CSR_FRAG_TRI = 12'hCD3;  // endereço do registro do triângulo

    // =========================================================================
    // Extensões Krypton
    //   custom-0 (0x0B), tipo R, funct3=0, funct7:
    //     0 KR.EXIT              termina as threads em execução
    //     1 KR.BAR               barreira do workgroup
    //     2 KR.BALLOT rd, rs1    rd = máscara das threads com rs1 != 0
    //     3 KR.FRAG   rd         obtém fragmentos do rasterizador
    //                            rd: [31] fim, [30] válido, [29] cobre (escrever),
    //                                [28] dono do pixel, [27:26] senha, [25:13] y, [12:0] x
    //     4 KR.ROP    rs1, rs2   escreve fragmento (rs1 = valor do KR.FRAG, rs2 = cor RGBA8)
    //     5 KR.PK8  rd, fs1, fs2 rd = {0, 0, unorm8(fs2), unorm8(fs1)}
    //     6 KR.PK8H rd, fs1, fs2 idem na metade alta do registrador
    //     7 KR.UP8  fd, rs1, #i  fd = byte i de rs1 / 255
    //     8 KR.MUL8 rd, rs1, rs2 produto por canal de duas cores RGBA8 (unorm)
    //   custom-1 (0x2B), tipo R4, funct3:
    //     0 KR.TEX rd, rs1=u, rs2=v, rs3=descritor   LOD automático (quad)
    //     1 KR.TEXL rd, rs1=u, rs2=v, rs3=descritor  nível 0
    //     2 KR.ROPD rs1=pos, rs2=cor, rs3=profundidade (late-Z)
    // =========================================================================
    localparam logic [6:0] OPC_CUSTOM0 = 7'h0B;
    localparam logic [6:0] OPC_CUSTOM1 = 7'h2B;

    // Unidades funcionais
    typedef enum logic [2:0] {
        FU_ALU = 3'd0, FU_MUL = 3'd1, FU_DIV = 3'd2, FU_FPU = 3'd3,
        FU_FDS = 3'd4, FU_LSU = 3'd5, FU_SFU = 3'd6, FU_TEX = 3'd7
    } fu_t;
    localparam int NUM_FU = 8;

    // ALU
    localparam logic [4:0] ALU_ADD = 5'd0,  ALU_SUB = 5'd1,  ALU_SLL = 5'd2,  ALU_SLT = 5'd3,
                           ALU_SLTU = 5'd4, ALU_XOR = 5'd5,  ALU_SRL = 5'd6,  ALU_SRA = 5'd7,
                           ALU_OR = 5'd8,   ALU_AND = 5'd9,  ALU_LUI = 5'd10, ALU_AUIPC = 5'd11,
                           ALU_JAL = 5'd12, ALU_JALR = 5'd13,
                           ALU_BEQ = 5'd16, ALU_BNE = 5'd17, ALU_BLT = 5'd20, ALU_BGE = 5'd21,
                           ALU_BLTU = 5'd22, ALU_BGEU = 5'd23;
    // MUL/DIV
    localparam logic [4:0] MD_MUL = 5'd0, MD_MULH = 5'd1, MD_MULHSU = 5'd2, MD_MULHU = 5'd3,
                           MD_DIV = 5'd4, MD_DIVU = 5'd5, MD_REM = 5'd6, MD_REMU = 5'd7,
                           MD_MUL8 = 5'd8;
    // FPU
    localparam logic [4:0] FP_ADD = 5'd0, FP_SUB = 5'd1, FP_MUL = 5'd2, FP_MADD = 5'd3,
                           FP_MSUB = 5'd4, FP_NMSUB = 5'd5, FP_NMADD = 5'd6, FP_SGNJ = 5'd7,
                           FP_SGNJN = 5'd8, FP_SGNJX = 5'd9, FP_MIN = 5'd10, FP_MAX = 5'd11,
                           FP_CVTWS = 5'd12, FP_CVTWUS = 5'd13, FP_MVXW = 5'd14, FP_EQ = 5'd15,
                           FP_LT = 5'd16, FP_LE = 5'd17, FP_CLASS = 5'd18, FP_CVTSW = 5'd19,
                           FP_CVTSWU = 5'd20, FP_MVWX = 5'd21, FP_DIV = 5'd22, FP_SQRT = 5'd23,
                           FP_PK8 = 5'd24, FP_PK8H = 5'd25, FP_UP8 = 5'd26;
    // LSU: op = {amo, store, unsigned, size[1:0]}
    localparam logic [4:0] LSU_FENCE = 5'b11111;
    // SFU
    localparam logic [4:0] SFU_CSRRW = 5'd1, SFU_CSRRS = 5'd2, SFU_CSRRC = 5'd3,
                           SFU_EXIT = 5'd8, SFU_BAR = 5'd9, SFU_BALLOT = 5'd10,
                           SFU_FRAG = 5'd11, SFU_ROP = 5'd12;
    // TEX
    localparam logic [4:0] TEX_AUTO = 5'd0, TEX_LOD0 = 5'd1;

    // Instrução decodificada
    typedef struct packed {
        fu_t         fu;
        logic [4:0]  op;
        amo_op_t     amo_op;
        logic [5:0]  rd;        // [5] = banco FP
        logic [5:0]  rs1;
        logic [5:0]  rs2;
        logic [5:0]  rs3;
        logic        wb;        // escreve rd
        logic        use_rs1;
        logic        use_rs2;
        logic        use_rs3;
        logic        use_imm;
        logic [31:0] imm;
        logic [2:0]  rm;        // 7 = dinâmico (frm)
        logic [11:0] csr;
        logic        csr_imm;   // CSRR*I: rs1 é o imediato
        logic        ctrl;      // trava o warp até a resolução (desvio/salto/exit/bar/CSR)
        logic        illegal;
    } dec_t;

    function automatic logic [5:0] xr(input logic [4:0] r); return {1'b0, r}; endfunction
    function automatic logic [5:0] fr(input logic [4:0] r); return {1'b1, r}; endfunction

    function automatic dec_t decode(input logic [31:0] ins);
        dec_t        d;
        logic [6:0]  opc, f7;
        logic [2:0]  f3;
        logic [4:0]  rd, rs1, rs2, rs3;
        logic [31:0] imm_i, imm_s, imm_b, imm_u, imm_j;
        opc = ins[6:0]; f3 = ins[14:12]; f7 = ins[31:25];
        rd = ins[11:7]; rs1 = ins[19:15]; rs2 = ins[24:20]; rs3 = ins[31:27];
        imm_i = {{20{ins[31]}}, ins[31:20]};
        imm_s = {{20{ins[31]}}, ins[31:25], ins[11:7]};
        imm_b = {{19{ins[31]}}, ins[31], ins[7], ins[30:25], ins[11:8], 1'b0};
        imm_u = {ins[31:12], 12'b0};
        imm_j = {{11{ins[31]}}, ins[31], ins[19:12], ins[20], ins[30:21], 1'b0};

        d = '0;
        d.fu  = FU_ALU;
        d.rd  = xr(rd); d.rs1 = xr(rs1); d.rs2 = xr(rs2); d.rs3 = fr(rs3);
        d.rm  = f3;
        d.csr = ins[31:20];
        d.illegal = 1'b0;
        if (ins[1:0] != 2'b11) d.illegal = 1'b1;
        case (opc)
            7'h37: begin d.op = ALU_LUI; d.imm = imm_u; d.use_imm = 1; d.wb = 1; end
            7'h17: begin d.op = ALU_AUIPC; d.imm = imm_u; d.use_imm = 1; d.wb = 1; end
            7'h6F: begin d.op = ALU_JAL; d.imm = imm_j; d.wb = 1; d.ctrl = 1; end
            7'h67: begin
                d.op = ALU_JALR; d.imm = imm_i; d.wb = 1; d.ctrl = 1; d.use_rs1 = 1;
                if (f3 != 0) d.illegal = 1;
            end
            7'h63: begin
                d.op = {2'b10, f3}; d.imm = imm_b; d.ctrl = 1; d.use_rs1 = 1; d.use_rs2 = 1;
                if (f3 == 3'd2 || f3 == 3'd3) d.illegal = 1;
            end
            7'h13: begin
                d.use_rs1 = 1; d.use_imm = 1; d.imm = imm_i; d.wb = 1;
                case (f3)
                    3'd0: d.op = ALU_ADD;
                    3'd1: begin d.op = ALU_SLL; if (f7 != 0) d.illegal = 1; end
                    3'd2: d.op = ALU_SLT;
                    3'd3: d.op = ALU_SLTU;
                    3'd4: d.op = ALU_XOR;
                    3'd5: begin
                        d.op = f7[5] ? ALU_SRA : ALU_SRL;
                        if (f7 != 7'h00 && f7 != 7'h20) d.illegal = 1;
                        d.imm = {27'b0, ins[24:20]};
                    end
                    3'd6: d.op = ALU_OR;
                    3'd7: d.op = ALU_AND;
                endcase
            end
            7'h33: begin
                d.use_rs1 = 1; d.use_rs2 = 1; d.wb = 1;
                if (f7 == 7'h01) begin
                    d.fu = f3[2] ? FU_DIV : FU_MUL;
                    d.op = {2'b0, f3};
                end else begin
                    case (f3)
                        3'd0: d.op = f7[5] ? ALU_SUB : ALU_ADD;
                        3'd1: d.op = ALU_SLL;
                        3'd2: d.op = ALU_SLT;
                        3'd3: d.op = ALU_SLTU;
                        3'd4: d.op = ALU_XOR;
                        3'd5: d.op = f7[5] ? ALU_SRA : ALU_SRL;
                        3'd6: d.op = ALU_OR;
                        3'd7: d.op = ALU_AND;
                    endcase
                    if (f7 != 7'h00 && !(f7 == 7'h20 && (f3 == 3'd0 || f3 == 3'd5))) d.illegal = 1;
                end
            end
            7'h03, 7'h07: begin // LOAD / LOAD-FP
                d.fu = FU_LSU; d.use_rs1 = 1; d.imm = imm_i; d.wb = 1;
                d.op = {3'b000, f3[1:0]} | {2'b0, f3[2], 2'b0};
                if (opc == 7'h07) begin d.rd = fr(rd); if (f3 != 3'd2) d.illegal = 1; end
                else if (f3 == 3'd3 || f3 == 3'd6 || f3 == 3'd7) d.illegal = 1;
            end
            7'h23, 7'h27: begin // STORE / STORE-FP
                d.fu = FU_LSU; d.use_rs1 = 1; d.use_rs2 = 1; d.imm = imm_s;
                d.op = {2'b01, 1'b0, f3[1:0]};
                if (opc == 7'h27) begin d.rs2 = fr(rs2); if (f3 != 3'd2) d.illegal = 1; end
                else if (f3 > 3'd2) d.illegal = 1;
            end
            7'h2F: begin // AMO e LR/SC (apenas .W)
                d.fu = FU_LSU; d.use_rs1 = 1; d.use_rs2 = 1; d.wb = 1;
                d.op = 5'b10010;
                case (ins[31:27])
                    5'h02: begin d.amo_op = AMO_LR; d.use_rs2 = 0; if (rs2 != 0) d.illegal = 1; end
                    5'h03: d.amo_op = AMO_SC;
                    5'h01: d.amo_op = AMO_SWAP;
                    5'h00: d.amo_op = AMO_ADD;
                    5'h04: d.amo_op = AMO_XOR;
                    5'h0C: d.amo_op = AMO_AND;
                    5'h08: d.amo_op = AMO_OR;
                    5'h10: d.amo_op = AMO_MIN;
                    5'h14: d.amo_op = AMO_MAX;
                    5'h18: d.amo_op = AMO_MINU;
                    5'h1C: d.amo_op = AMO_MAXU;
                    default: d.illegal = 1;
                endcase
                if (f3 != 3'd2) d.illegal = 1;
            end
            7'h0F: begin // FENCE / FENCE.I
                d.fu = FU_LSU; d.op = LSU_FENCE;
            end
            7'h73: begin // SYSTEM
                d.fu = FU_SFU; d.use_rs1 = (f3[2] == 0); d.wb = 1; d.ctrl = 1;
                d.csr_imm = f3[2];
                d.imm = {27'b0, rs1};
                case (f3[1:0])
                    2'd1: d.op = SFU_CSRRW;
                    2'd2: d.op = SFU_CSRRS;
                    2'd3: d.op = SFU_CSRRC;
                    default: d.illegal = 1; // ECALL/EBREAK/xRET
                endcase
                // CSRRS/CSRRC com rs1 = x0 (ou imediato 0) só leem: não precisam travar o warp
                // (fflags/fcsr esperam as operações de FP anteriores e travam o warp)
                if (f3[1:0] != 2'd1 && rs1 == 5'd0 && ins[31:20] != CSR_FFLAGS && ins[31:20] != CSR_FCSR) d.ctrl = 0;
            end
            7'h43, 7'h47, 7'h4B, 7'h4F: begin // FMADD/FMSUB/FNMSUB/FNMADD
                d.fu = FU_FPU; d.rd = fr(rd); d.rs1 = fr(rs1); d.rs2 = fr(rs2); d.rs3 = fr(rs3);
                d.use_rs1 = 1; d.use_rs2 = 1; d.use_rs3 = 1; d.wb = 1;
                d.op = (opc == 7'h43) ? FP_MADD : (opc == 7'h47) ? FP_MSUB :
                       (opc == 7'h4B) ? FP_NMSUB : FP_NMADD;
                if (ins[26:25] != 2'b00) d.illegal = 1;
            end
            7'h53: begin // OP-FP
                d.fu = FU_FPU; d.rd = fr(rd); d.rs1 = fr(rs1); d.rs2 = fr(rs2);
                d.use_rs1 = 1; d.use_rs2 = 1; d.wb = 1;
                case (f7)
                    7'h00: d.op = FP_ADD;
                    7'h04: d.op = FP_SUB;
                    7'h08: d.op = FP_MUL;
                    7'h0C: begin d.op = FP_DIV; d.fu = FU_FDS; end
                    7'h2C: begin d.op = FP_SQRT; d.fu = FU_FDS; d.use_rs2 = 0; end
                    7'h10: begin
                        d.op = (f3 == 0) ? FP_SGNJ : (f3 == 1) ? FP_SGNJN : FP_SGNJX;
                        if (f3 > 2) d.illegal = 1;
                    end
                    7'h14: begin d.op = f3[0] ? FP_MAX : FP_MIN; if (f3 > 1) d.illegal = 1; end
                    7'h60: begin
                        d.op = rs2[0] ? FP_CVTWUS : FP_CVTWS; d.rd = xr(rd); d.use_rs2 = 0;
                        if (rs2 > 1) d.illegal = 1;
                    end
                    7'h70: begin
                        d.op = (f3 == 0) ? FP_MVXW : FP_CLASS; d.rd = xr(rd); d.use_rs2 = 0;
                        if (f3 > 1) d.illegal = 1;
                    end
                    7'h50: begin
                        d.op = (f3 == 2) ? FP_EQ : (f3 == 1) ? FP_LT : FP_LE; d.rd = xr(rd);
                        if (f3 > 2) d.illegal = 1;
                    end
                    7'h68: begin
                        d.op = rs2[0] ? FP_CVTSWU : FP_CVTSW; d.rs1 = xr(rs1); d.use_rs2 = 0;
                        if (rs2 > 1) d.illegal = 1;
                    end
                    7'h78: begin d.op = FP_MVWX; d.rs1 = xr(rs1); d.use_rs2 = 0; end
                    default: d.illegal = 1;
                endcase
            end
            OPC_CUSTOM0: begin
                d.fu = FU_SFU;
                case (f7)
                    7'd0: begin d.op = SFU_EXIT; d.ctrl = 1; end
                    7'd1: begin d.op = SFU_BAR; d.ctrl = 1; end
                    7'd2: begin d.op = SFU_BALLOT; d.use_rs1 = 1; d.wb = 1; end
                    7'd3: begin d.op = SFU_FRAG; d.wb = 1; d.ctrl = 1; end
                    7'd4: begin d.op = SFU_ROP; d.use_rs1 = 1; d.use_rs2 = 1; end
                    7'd5, 7'd6: begin d.fu = FU_FPU; d.op = f7[0] ? FP_PK8 : FP_PK8H; d.wb = 1;
                                      d.rs1 = fr(rs1); d.rs2 = fr(rs2); d.use_rs1 = 1; d.use_rs2 = 1; end
                    7'd7: begin d.fu = FU_FPU; d.op = FP_UP8; d.wb = 1; d.rd = fr(rd); d.use_rs1 = 1;
                                d.use_imm = 1; d.imm = {30'b0, rs2[1:0]}; end
                    7'd8: begin d.fu = FU_MUL; d.op = MD_MUL8; d.wb = 1; d.use_rs1 = 1; d.use_rs2 = 1; end
                    default: d.illegal = 1;
                endcase
                if (f3 != 0) d.illegal = 1;
            end
            OPC_CUSTOM1: begin
                d.rs3 = xr(rs3);
                d.use_rs1 = 1; d.use_rs2 = 1; d.use_rs3 = 1;
                case (f3)
                    3'd0, 3'd1: begin d.fu = FU_TEX; d.op = {4'b0, f3[0]}; d.wb = 1;
                                      d.rs1 = fr(rs1); d.rs2 = fr(rs2); end
                    3'd2: begin d.fu = FU_SFU; d.op = SFU_ROP; d.rs3 = fr(rs3); d.imm = 32'd1; end
                    default: d.illegal = 1;
                endcase
            end
            default: d.illegal = 1;
        endcase
        if (d.rd == 6'd0) d.wb = 1'b0;   // x0 nunca é escrito (a instrução ainda completa)
        return d;
    endfunction

endpackage
