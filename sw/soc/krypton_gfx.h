/*
 * krypton_gfx.h — API gráfica mínima sobre o krypton_drv.h, para jogos bare-metal nas
 * CPUs Nebula e Supernova.
 *
 *   krg_init(&g, &dev, cfg)
 *   por quadro:  krg_begin(&g);  krg_draw(&g, &malha, &estado, mvp) ...;  seq = krg_end(&g);
 *
 * Até KRG_FRAMES quadros ficam em voo: a CPU prepara o quadro n+1 enquanto a GPU desenha o n.
 * Cada quadro tem os próprios descritores e buffers intermediários, então nada é reescrito
 * enquanto a GPU lê; krg_begin só espera quando o quadro mais antigo ainda não terminou.
 */
#ifndef KRYPTON_GFX_H
#define KRYPTON_GFX_H
#include "krypton_drv.h"
#include "kr_gfx.h"

#define KRG_FRAMES   2
#define KRG_MAX_DRAW 256

typedef struct { uint32_t vin, idx, nverts, ntris; } krg_mesh_t;
typedef struct { uint32_t rop, cull, tex, alpha_test; } krg_state_t;
typedef struct {
    uint32_t width, height;
    uint32_t clear_color;
    uint32_t max_verts, max_tris;            /* por quadro, somando todos os draws */
    uint32_t pc_vs, pc_setup, pc_fs;         /* g_vs, g_setup e g_fs já carregados */
    uint32_t heap, heap_end;                 /* VA da GPU livre para a API */
} krg_cfg_t;

typedef struct {
    uint32_t color, rt, draws, vpos, vary, tris, ovf_vary, ovf_ctr, pool, seq;
} krg_frame_t;

typedef struct {
    kr_dev_t *dev;
    krg_cfg_t c;
    krg_frame_t f[KRG_FRAMES];
    uint32_t pitch, depth, pool_size, ovf, gsize;
    uint32_t cur, ndraw, nvert, ntri;
    uint32_t dropped;                        /* draws recusados por falta de espaço */
} krg_t;

static inline uint32_t krg_alloc(krg_t *g, uint32_t size) {
    uint32_t a = (g->c.heap + 63) & ~63u;
    if (a + size > g->c.heap_end || a + size < a) return 0;
    g->c.heap = a + size;
    return a;
}

/* 0 = ok; -1 = heap insuficiente */
static inline int krg_init(krg_t *g, kr_dev_t *dev, const krg_cfg_t *cfg) {
    g->dev = dev; g->c = *cfg;
    g->pitch = (cfg->width * 4 + 63) & ~63u;
    g->pool_size = 1u << 20;
    g->ovf = cfg->max_tris / 4 + 256;        /* triângulos extras do recorte */
    g->gsize = (kr_rd(KR_REG_CONFIG) >> 16) & 0xFF;
    g->cur = 0; g->ndraw = g->nvert = g->ntri = 0; g->dropped = 0;
    if (!(g->depth = krg_alloc(g, g->pitch * cfg->height))) return -1;
    for (int i = 0; i < KRG_FRAMES; i++) {
        krg_frame_t *f = &g->f[i];
        f->seq = 0;
        if (!(f->color    = krg_alloc(g, g->pitch * cfg->height)) || !(f->rt = krg_alloc(g, 64)) ||
            !(f->draws    = krg_alloc(g, KRG_MAX_DRAW * sizeof(kr_draw_t))) ||
            !(f->vpos     = krg_alloc(g, cfg->max_verts * sizeof(kr_vpos_t))) ||
            !(f->vary     = krg_alloc(g, cfg->max_verts * sizeof(kr_vary_t))) ||
            !(f->tris     = krg_alloc(g, (cfg->max_tris + g->ovf) * sizeof(kr_tri_t))) ||
            !(f->ovf_vary = krg_alloc(g, 4 * g->ovf * sizeof(kr_vary_t))) ||
            !(f->ovf_ctr  = krg_alloc(g, 64)) || !(f->pool = krg_alloc(g, g->pool_size))) return -1;
        volatile kr_rt_t *rt = kr_ptr(f->rt);
        rt->color_base = f->color; rt->color_pitch = g->pitch; rt->width = cfg->width; rt->height = cfg->height;
        rt->depth_base = g->depth; rt->depth_pitch = g->pitch;
        rt->clear_color = cfg->clear_color; rt->clear_depth = 1.0f;
        rt->flags = KR_RT_CLEAR_COLOR | KR_RT_CLEAR_DEPTH;   /* a profundidade nunca sai do tile */
    }
    return 0;
}

/* espera o quadro que ocupava este lugar; <0 em erro da GPU */
static inline int krg_begin(krg_t *g) {
    krg_frame_t *f = &g->f[g->cur];
    int r = f->seq ? kr_wait(g->dev, f->seq) : 0;
    volatile uint32_t *ctr = kr_ptr(f->ovf_ctr);
    ctr[0] = 0; ctr[1] = 0;
    g->ndraw = g->nvert = g->ntri = 0;
    return r;
}

static inline int krg_draw(krg_t *g, const krg_mesh_t *m, const krg_state_t *s, const float mvp[16]) {
    krg_frame_t *f = &g->f[g->cur];
    if (g->ndraw == KRG_MAX_DRAW || g->nvert + m->nverts > g->c.max_verts || g->ntri + m->ntris > g->c.max_tris) {
        g->dropped++;
        return -1;
    }
    volatile kr_draw_t *d = (volatile kr_draw_t *)kr_ptr(f->draws) + g->ndraw++;
    d->nverts = m->nverts; d->ntris = m->ntris; d->vin = m->vin; d->idx = m->idx;
    d->vpos = f->vpos + g->nvert * sizeof(kr_vpos_t);
    d->vary = f->vary + g->nvert * sizeof(kr_vary_t);
    d->tri_out = f->tris + g->ntri * sizeof(kr_tri_t);
    d->rop_state = s->rop; d->cull = s->cull; d->tex = s->tex; d->alpha_test = s->alpha_test;
    d->vp_x = 0; d->vp_y = 0; d->vp_w = g->c.width; d->vp_h = g->c.height;
    for (int i = 0; i < 16; i++) d->mvp[i] = mvp[i];
    d->tri_base = f->tris; d->ovf_max = g->ovf;
    d->ovf_vary = f->ovf_vary; d->ovf_vmax = 4 * g->ovf; d->ovf_ctr = f->ovf_ctr;
    g->nvert += m->nverts; g->ntri += m->ntris;
    return 0;
}

/* envia o quadro (vértices, setup e DRAW) e devolve o fence dele */
static inline uint32_t krg_end(krg_t *g) {
    krg_frame_t *f = &g->f[g->cur];
    volatile kr_draw_t *d = (volatile kr_draw_t *)kr_ptr(f->draws);
    /* os extras do recorte ficam logo depois dos registros usados neste quadro */
    for (uint32_t k = 0; k < g->ndraw; k++) d[k].ovf_first = g->ntri;
    for (int pass = 0; pass < 2; pass++)
        for (uint32_t k = 0; k < g->ndraw; k++) {
            uint32_t n = pass ? d[k].ntris : d[k].nverts;
            kr_cmd_t c = {{KR_CMD_DISPATCH | (k + 1 < g->ndraw ? KR_DISPATCH_ASYNC : 0), pass ? g->c.pc_setup : g->c.pc_vs,
                           (uint32_t)(f->draws + k * sizeof(kr_draw_t)), (n + g->gsize - 1) / g->gsize, g->gsize, 0, 0, 0}};
            kr_queue(g->dev, &c);
        }
    kr_cmd_t c = {{KR_CMD_DRAW, f->tris, g->ntri, f->rt, g->c.pc_fs, 0, f->pool, g->pool_size}};
    kr_queue(g->dev, &c);
    f->seq = kr_fence(g->dev);               /* o fence toca o doorbell */
    g->cur = (g->cur + 1) % KRG_FRAMES;
    return f->seq;
}
#endif
