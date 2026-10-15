/*
 * kr_gfx.h — pipeline 3D programável da Krypton (estruturas compartilhadas entre
 * driver, vertex shader, setup e fragment shader).
 *
 *  Por draw:  DISPATCH(g_vs)    vértices  -> kr_vout_t (clip space + atributos)
 *             DISPATCH(g_setup) triângulos -> kr_tri_t (2 por triângulo, após recorte)
 *                                            + kr_attr_t (atributos / w por vértice)
 *  Por passe: DRAW(g_fs)        binning + rasterização + FS + ROP em tiles
 */
#ifndef KR_GFX_H
#define KR_GFX_H

#include <stdint.h>
#include "krypton_hw.h"

typedef struct {                 /* vértice de entrada (24 B) */
    float    x, y, z;
    float    u, v;
    uint32_t rgba;
} kr_vtx_t;

typedef struct {                 /* vértice transformado (32 B) */
    float x, y, z, w;            /* clip space (D3D: 0 <= z <= w) */
    float u, v;
    uint32_t rgba;
    uint32_t pad;
} kr_vout_t;

typedef struct {                 /* atributos do triângulo de saída (128 B) */
    float    iw[3];              /* 1/w por vértice */
    float    uw[3], vw[3];       /* u/w, v/w */
    float    cw[3][4];           /* cor/w (0..1) */
    uint32_t tex;                /* descritor de textura (0 = nenhum) */
    uint32_t alpha_test;         /* 1: descarta alfa < 0.5 */
    uint32_t pad[8];
} kr_attr_t;

#define KR_CULL_NONE 0
#define KR_CULL_BACK 1

typedef struct {                 /* parâmetros de um draw (256 B) */
    uint32_t nverts, ntris;
    uint32_t vin, vout, idx;     /* ponteiros (VA da GPU) */
    uint32_t tri_out, attr_out;  /* 2 slots por triângulo de entrada */
    uint32_t rop_state, cull, tex, alpha_test;
    float    vp_x, vp_y, vp_w, vp_h;
    float    mvp[16];            /* coluna-maior: clip = M * (x,y,z,1) */
    uint32_t pad[33];
} kr_draw_t;

typedef struct {                 /* argumentos do fragment shader */
    uint32_t dummy;
} kr_fs_args_t;

/* int64 -> float com arredondamento correto (RV32 não tem a conversão em hardware) */
static inline float kr_i64_to_f(int64_t v) {
    int neg = v < 0;
    uint64_t m = neg ? -(uint64_t)v : (uint64_t)v;
    int sh = 0;
    while (m >= (1ull << 31)) { m = (m >> 1) | (m & 1); sh++; }   /* mantém o sticky */
    float f = (float)(int32_t)m;
    while (sh--) f *= 2.0f;
    return neg ? -f : f;
}

static inline float kr_unorm8(uint32_t c, int sh) { return (float)((c >> sh) & 255) * (1.0f / 255.0f); }
static inline uint32_t kr_to_unorm8(float f) {
    if (!(f > 0.0f)) return 0;
    if (f >= 1.0f) return 255;
    return (uint32_t)(f * 255.0f + 0.5f);
}

/* Shading de um fragmento (usado pelo FS e pelo modelo de referência).
 * Devolve 0 para descartar. */
#if defined(__cplusplus)
extern "C" uint32_t kr_tex(float u, float v, const void *desc);
#elif defined(KR_HOST)
uint32_t kr_tex(float u, float v, const void *desc);
#endif
static inline int kr_fs_shade(const kr_attr_t *a, float l1, float l2, uint32_t *out) {
    float l0 = 1.0f - l1 - l2;
    float iw = l0 * a->iw[0] + l1 * a->iw[1] + l2 * a->iw[2];
    float w  = 1.0f / iw;
    float u = (l0 * a->uw[0] + l1 * a->uw[1] + l2 * a->uw[2]) * w;
    float v = (l0 * a->vw[0] + l1 * a->vw[1] + l2 * a->vw[2]) * w;
    float c[4];
    for (int k = 0; k < 4; k++) c[k] = (l0 * a->cw[0][k] + l1 * a->cw[1][k] + l2 * a->cw[2][k]) * w;
    if (a->tex) {
        uint32_t t = kr_tex(u, v, (const void *)(uintptr_t)a->tex);
        for (int k = 0; k < 4; k++) c[k] = c[k] * kr_unorm8(t, 8 * k);
    }
    if (a->alpha_test && c[3] < 0.5f) return 0;
    *out = kr_to_unorm8(c[0]) | (kr_to_unorm8(c[1]) << 8) | (kr_to_unorm8(c[2]) << 16) | (kr_to_unorm8(c[3]) << 24);
    return 1;
}

#endif
