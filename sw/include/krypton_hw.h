/*
 * krypton_hw.h — interface de hardware da GPU Krypton para o driver (CPU RISC-V
 * Nebula ou Supernova) e estruturas compartilhadas com os shaders.
 */
#ifndef KRYPTON_HW_H
#define KRYPTON_HW_H

#include <stdint.h>

/* ---------------- registradores (AXI4-Lite, offsets em bytes) ---------------- */
#define KR_REG_ID            0x000   /* 0x4B525931 "KRY1"                          */
#define KR_REG_CONFIG        0x004   /* [7:0] núcleos [15:8] warps [23:16] threads  */
#define KR_REG_STATUS        0x008   /* [0] ocupada [1] erro [2] falta MMU [3] AXI [4] comando inválido */
#define KR_REG_CONTROL       0x00C   /* [0] reset por software [1] limpa erros      */
#define KR_REG_RB_BASE       0x010
#define KR_REG_RB_SIZE       0x014
#define KR_REG_RB_WPTR       0x018
#define KR_REG_RB_RPTR       0x01C
#define KR_REG_IRQ_STATUS    0x020   /* W1C: [0] fence [1] erro [2] falta MMU       */
#define KR_REG_IRQ_ENABLE    0x024
#define KR_REG_FENCE_VALUE   0x028
#define KR_REG_LOCAL_BASE    0x02C
#define KR_REG_STACK_LOG2    0x030
#define KR_REG_MEM_BASE_LO   0x034
#define KR_REG_MEM_BASE_HI   0x038
#define KR_REG_MMU_CTRL      0x03C
#define KR_REG_MMU_ROOT_LO   0x040
#define KR_REG_MMU_ROOT_HI   0x044
#define KR_REG_MMU_FAULT_VA  0x048
#define KR_REG_MMU_FAULT_CAUSE 0x04C
#define KR_REG_ERR_PC        0x050
#define KR_REG_ERR_INSTR     0x054
#define KR_REG_ERR_WHERE     0x058
#define KR_REG_PERF(n)       (0x080 + 4 * (n))

enum kr_perf {
    KR_PERF_CYCLES_LO, KR_PERF_CYCLES_HI, KR_PERF_BUSY, KR_PERF_INSTRS, KR_PERF_ACTIVE,
    KR_PERF_IC_MISS, KR_PERF_DC_MISS, KR_PERF_L2_HIT, KR_PERF_L2_MISS, KR_PERF_TLB_MISS,
    KR_PERF_CMDS, KR_PERF_TRIS, KR_PERF_BINS, KR_PERF_QUADS, KR_PERF_PIXELS, KR_PERF_TEX
};

/* ---------------- comandos (32 bytes no ring buffer) ---------------- */
#define KR_CMD_DISPATCH  0x01   /* pc, args, n_groups, group_size                         */
#define KR_CMD_DRAW      0x02   /* tri_base, tri_count, rt_desc, fs_pc, fs_args, pool, sz */
#define KR_CMD_FENCE     0x03   /* addr, value; flag KR_FENCE_IRQ                         */
#define KR_CMD_CACHE     0x04   /* KR_CACHE_*                                             */
#define KR_FENCE_IRQ     (1u << 8)
#define KR_DISPATCH_ASYNC (1u << 8)  /* o próximo DISPATCH não espera este (sem dependência entre eles) */
#define KR_CACHE_FLUSH_L2 (1u << 8)
#define KR_CACHE_INVAL_L2 (1u << 9)
#define KR_CACHE_INVAL_L1 (1u << 10)

typedef struct { uint32_t w[8]; } kr_cmd_t;

/* ---------------- gráficos ---------------- */
/* estado do ROP */
#define KR_Z_NEVER 0
#define KR_Z_LESS 1
#define KR_Z_EQUAL 2
#define KR_Z_LEQUAL 3
#define KR_Z_GREATER 4
#define KR_Z_NOTEQUAL 5
#define KR_Z_GEQUAL 6
#define KR_Z_ALWAYS 7
#define KR_ROP_ZFUNC(f)   ((f) & 7)
#define KR_ROP_ZTEST      (1u << 3)
#define KR_ROP_ZWRITE     (1u << 4)
#define KR_ROP_BLEND      (1u << 5)
#define KR_ROP_SRC(f)     ((f) << 6)
#define KR_ROP_DST(f)     ((f) << 10)
#define KR_ROP_LATEZ      (1u << 14)
#define KR_ROP_NOCOLOR    (1u << 15)
enum { KR_BF_ZERO, KR_BF_ONE, KR_BF_SRC_COLOR, KR_BF_INV_SRC_COLOR, KR_BF_SRC_ALPHA,
       KR_BF_INV_SRC_ALPHA, KR_BF_DST_COLOR, KR_BF_INV_DST_COLOR, KR_BF_DST_ALPHA, KR_BF_INV_DST_ALPHA };
#define KR_TRI_CULLED     (1u << 16)
/* o recorte gerou mais n triângulos (0..7): registros user[1] .. user[1]+n-1, desenhados
 * logo depois deste (a ordem das primitivas é mantida). Só vale nos registros [0, tri_count) */
#define KR_TRI_CHAIN(n)   ((uint32_t)(n) << 17)
#define KR_TRI_NCHAIN(s)  (((s) >> 17) & 7)

/* registro de triângulo (64 B), produzido pelo estágio de setup */
typedef struct {
    int32_t  x0, y0, x1, y1, x2, y2;   /* ponto fixo 24.8 */
    float    z0, z1, z2;
    float    inv_area;                 /* 1 / ((x1-x0)*(y2-y0) - (y1-y0)*(x2-x0)) */
    uint32_t state;                    /* [15:0] ROP, [16] descartado, [19:17] encadeados */
    uint32_t user[5];                  /* livre para o shader (user[1] só se encadeado) */
} kr_tri_t;

/* render target (64 B) */
#define KR_RT_CLEAR_COLOR (1u << 0)
#define KR_RT_CLEAR_DEPTH (1u << 1)
#define KR_RT_STORE_DEPTH (1u << 2)
#define KR_RT_NO_COLOR    (1u << 3)
typedef struct {
    uint32_t color_base, color_pitch, width, height;
    uint32_t depth_base, depth_pitch, clear_color;
    float    clear_depth;
    uint32_t flags;
    uint32_t pad[7];
} kr_rt_t;

/* textura (64 B), níveis de mipmap empacotados */
#define KR_TEX_RGBA8      0          /* linhas consecutivas (ex.: render target)              */
#define KR_TEX_RGBA8_TILED 1         /* blocos 4x4 de 64 B: preferível para amostragem        */
#define KR_TEX_RGB565     2
#define KR_TEX_L8         3          /* (l, l, l, 1) */
#define KR_TEX_A8         4          /* (1, 1, 1, a) */
#define KR_TEX_BC1        5          /* 4 bits/texel */
#define KR_TEX_BC3        6          /* 8 bits/texel */
#define KR_TEX_FMT(f)     ((uint32_t)(f) << 19)
#define KR_WRAP_REPEAT 0
#define KR_WRAP_CLAMP  1
#define KR_WRAP_MIRROR 2
#define KR_MIP_NONE    0
#define KR_MIP_NEAREST 1
#define KR_MIP_LINEAR  2
#define KR_TEX_CFG(lw, lh, nlev, wu, wv, bilinear, mip) \
    ((uint32_t)(lw) | ((uint32_t)(lh) << 4) | ((uint32_t)((nlev) - 1) << 8) | ((uint32_t)(wu) << 12) | \
     ((uint32_t)(wv) << 14) | ((uint32_t)(bilinear) << 16) | ((uint32_t)(mip) << 17))
typedef struct {
    uint32_t base, cfg;
    uint32_t level_off[13];
    uint32_t pad;
} kr_tex_t;

#endif
