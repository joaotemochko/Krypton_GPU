/*
 * kr_gfx.h — pipeline 3D programável da Krypton (estruturas compartilhadas entre
 * driver, vertex shader, setup e fragment shader).
 *
 *  Por draw:  DISPATCH(g_vs)    vértices   -> kr_vpos_t (tela) + kr_vary_t (atributos)
 *             DISPATCH(g_setup) triângulos -> kr_tri_t (1 por triângulo; o recorte encadeia extras)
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

typedef struct {                 /* posição na tela (16 B): só o setup lê */
    int32_t  x, y;               /* ponto fixo 24.8 */
    float    z;
    uint32_t oc;                 /* [5:0] fora do frustum, [12:8] exige recorte (KR_OC_*) */
} kr_vpos_t;
typedef struct {                 /* atributos do vértice (16 B): só o fragment shader lê */
    float    iw;                 /* 1/w */
    float    u, v;
    uint32_t rgba;
} kr_vary_t;
#define KR_OC_REJECT 0x3Fu
#define KR_OC_CLIP(oc) (((oc) >> 8) & 31)

#define KR_CULL_NONE 0
#define KR_CULL_BACK 1

typedef struct {                 /* parâmetros de um draw (256 B) */
    uint32_t nverts, ntris;
    uint32_t vin, idx;           /* entrada (VA da GPU) */
    uint32_t vpos, vary;         /* saída do vertex shader */
    uint32_t tri_out;            /* 1 registro por triângulo de entrada */
    uint32_t rop_state, cull;
    uint32_t tex;                /* descritor de textura (0 = nenhum) */
    uint32_t alpha_test;         /* 1: descarta alfa < 0.5 */
    float    vp_x, vp_y, vp_w, vp_h;
    float    mvp[16];            /* coluna-maior: clip = M * (x,y,z,1) */
    /* recorte: triângulos extras nos registros [ovf_first, ovf_first + ovf_max) do passe e
     * vértices novos em ovf_vary[0 .. ovf_vmax) */
    uint32_t tri_base;           /* registro 0 do passe */
    uint32_t ovf_first, ovf_max;
    uint32_t ovf_vary, ovf_vmax;
    uint32_t ovf_ctr;            /* uint32_t[2]: triângulos e vértices usados (zerar a cada passe) */
    uint32_t pad[27];
} kr_draw_t;
/* uso de kr_tri_t.user: [0] kr_draw_t, [1] primeiro encadeado, [2..4] kr_vary_t dos vértices */
/* Banda de guarda: |x|,|y| <= KR_GUARD * w depois do recorte. O rasterizador aceita
 * |coordenada| < 32768 pixels, o que vale para viewports de até 7000 pixels. */
#define KR_GUARD 8.0f

typedef struct {                 /* argumentos do fragment shader */
    uint32_t dummy;
} kr_fs_args_t;

#define KR_FMA(a, b, c) __builtin_fmaf(a, b, c)

/* int64 -> float (erro < 1 ulp; RV32 não tem a conversão em hardware) */
static inline float kr_i64_to_f(int64_t v) {
    return KR_FMA((float)(int32_t)(v >> 32), 4294967296.0f, (float)(uint32_t)v);
}

/* Shading de um fragmento (usado pelo FS e pelo modelo de referência).
 * Devolve 0 para descartar. */
#if !defined(__cplusplus) && (defined(KR_HOST) || __riscv_xlen == 32)   /* GPU ou modelo de referência; não a CPU RV64 */
#ifdef KR_HOST
uint32_t kr_tex(float u, float v, const void *desc);
#endif
static inline int kr_fs_shade(const kr_tri_t *t, float l1, float l2, uint32_t *out) {
    const kr_draw_t *d = (const kr_draw_t *)(uintptr_t)t->user[0];
    const kr_vary_t *v0 = (const kr_vary_t *)(uintptr_t)t->user[2];
    const kr_vary_t *v1 = (const kr_vary_t *)(uintptr_t)t->user[3];
    const kr_vary_t *v2 = (const kr_vary_t *)(uintptr_t)t->user[4];
    /* baricêntricas corrigidas pela perspectiva: uma divisão para todos os atributos */
    float iw0 = v0->iw, iw1 = v1->iw, iw2 = v2->iw;
    float w  = 1.0f / KR_FMA(l2, iw2 - iw0, KR_FMA(l1, iw1 - iw0, iw0));
    float b1 = l1 * iw1 * w, b2 = l2 * iw2 * w;
#define KR_LERP(a0, a1, a2) ({ float __a = (a0); KR_FMA(b2, (a2) - __a, KR_FMA(b1, (a1) - __a, __a)); })
    uint32_t tex = d->tex, c, c0 = v0->rgba, c1 = v1->rgba, c2 = v2->rgba;
    if (c0 == c1 && c0 == c2) c = c0;
    else
        c = kr_pk8 (KR_LERP(kr_up8(c0, 0), kr_up8(c1, 0), kr_up8(c2, 0)), KR_LERP(kr_up8(c0, 1), kr_up8(c1, 1), kr_up8(c2, 1))) |
            kr_pk8h(KR_LERP(kr_up8(c0, 2), kr_up8(c1, 2), kr_up8(c2, 2)), KR_LERP(kr_up8(c0, 3), kr_up8(c1, 3), kr_up8(c2, 3)));
    if (tex) c = kr_mul8(c, kr_tex(KR_LERP(v0->u, v1->u, v2->u), KR_LERP(v0->v, v1->v, v2->v), (const void *)(uintptr_t)tex));
#undef KR_LERP
    *out = c;
    return !(d->alpha_test && !(c >> 31));
}
#endif /* shading */

/* atributos em forma de plano, lineares na tela (g_fs_tex, usado pelos testes de textura) */
typedef struct { float u0, du1, du2, v0, dv1, dv2; uint32_t tex, pad; } kr_plane_t;

#endif
