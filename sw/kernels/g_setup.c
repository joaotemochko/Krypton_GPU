/* Setup de primitivas: descarte, recorte (near + banda de guarda), culling e registros.
 *
 * O triângulo de entrada i grava o registro i, com ponteiros para os atributos dos seus
 * vértices. Quase todos seguem direto; os que cruzam o plano near ou a banda de guarda viram
 * um leque de vértices novos: o primeiro triângulo fica no registro i e os demais, na área
 * de extras, encadeados a ele (KR_TRI_CHAIN). */
#include "kr.h"
#include "kr_gfx.h"
#include "kr_xform.h"

static inline __attribute__((always_inline))
uint32_t emit(const kr_draw_t *d, kr_tri_t *t, const int32_t *x, const int32_t *y, const float *z,
              uint32_t a0, uint32_t a1, uint32_t a2) {
    int64_t area = (int64_t)(x[1] - x[0]) * (y[2] - y[0]) - (int64_t)(y[1] - y[0]) * (x[2] - x[0]);
    if (area == 0 || (d->cull == KR_CULL_BACK && area > 0)) return KR_TRI_CULLED;
    /* sem nenhum centro de pixel no retângulo envolvente: nada a desenhar */
    int32_t x0 = x[0], x1 = x[0], y0 = y[0], y1 = y[0];
    for (int k = 1; k < 3; k++) {
        x0 = x[k] < x0 ? x[k] : x0; x1 = x[k] > x1 ? x[k] : x1;
        y0 = y[k] < y0 ? y[k] : y0; y1 = y[k] > y1 ? y[k] : y1;
    }
    if (((x0 + 127) >> 8) > ((x1 - 128) >> 8) || ((y0 + 127) >> 8) > ((y1 - 128) >> 8)) return KR_TRI_CULLED;
    t->x0 = x[0]; t->y0 = y[0]; t->x1 = x[1]; t->y1 = y[1]; t->x2 = x[2]; t->y2 = y[2];
    t->z0 = z[0]; t->z1 = z[1]; t->z2 = z[2];
    t->inv_area = 1.0f / kr_i64_to_f(area);
    t->user[0] = (uint32_t)(uintptr_t)d;
    t->user[2] = a0; t->user[3] = a1; t->user[4] = a2;
    return d->rop_state;
}

/* distância de um vértice ao plano p (>= 0: dentro) */
static inline float dist(const kr_clip_t *v, int p) {
    switch (p) {
    case 0: return v->z;
    case 1: return KR_GUARD * v->w - v->x;
    case 2: return KR_GUARD * v->w + v->x;
    case 3: return KR_GUARD * v->w - v->y;
    default: return KR_GUARD * v->w + v->y;
    }
}

/* caminho raro: recorte Sutherland-Hodgman em coordenadas baricêntricas */
static __attribute__((noinline)) void clipped(const kr_draw_t *d, kr_tri_t *t, const uint32_t *idx, uint32_t planes) {
    const kr_vtx_t *in3[3];
    kr_clip_t v[3];
    for (int k = 0; k < 3; k++) { in3[k] = (const kr_vtx_t *)(uintptr_t)d->vin + idx[k]; v[k] = kr_xform(d, in3[k]); }
    float buf[2][8][3];
    int cur = 0, n = 3;
    for (int k = 0; k < 3; k++) for (int j = 0; j < 3; j++) buf[0][k][j] = (k == j) ? 1.0f : 0.0f;
    for (int p = 0; p < 5; p++) {
        if (!((planes >> p) & 1)) continue;
        float e0 = dist(&v[0], p), e1 = dist(&v[1], p), e2 = dist(&v[2], p);
        const float (*in)[3] = buf[cur];
        float (*o)[3] = buf[cur ^ 1];
        int m = 0;
        const float *a = in[n - 1];
        float da = KR_FMA(a[2], e2, KR_FMA(a[1], e1, a[0] * e0));
        for (int k = 0; k < n; k++) {
            const float *c = in[k];
            float dc = KR_FMA(c[2], e2, KR_FMA(c[1], e1, c[0] * e0));
            if ((da >= 0.0f) != (dc >= 0.0f) && m < 8) {
                /* sempre de dentro para fora: arestas compartilhadas geram o mesmo ponto */
                const float *q0 = da >= 0.0f ? a : c, *q1 = da >= 0.0f ? c : a;
                float x0 = da >= 0.0f ? da : dc, x1 = da >= 0.0f ? dc : da;
                float s = x0 / (x0 - x1);
                for (int j = 0; j < 3; j++) o[m][j] = KR_FMA(q1[j] - q0[j], s, q0[j]);
                m++;
            }
            if (dc >= 0.0f && m < 8) { for (int j = 0; j < 3; j++) o[m][j] = c[j]; m++; }
            a = c; da = dc;
        }
        n = m; cur ^= 1;
        if (n < 3) { t->state = KR_TRI_CULLED; return; }
    }
    /* vértices do leque */
    uint32_t *ctr = (uint32_t *)(uintptr_t)d->ovf_ctr;
    uint32_t extra = n - 3, first = 0, va = __atomic_fetch_add(&ctr[1], (uint32_t)n, __ATOMIC_RELAXED);
    if (va + n > d->ovf_vmax) { t->state = KR_TRI_CULLED; return; }      /* área esgotada */
    if (extra) {
        uint32_t k = __atomic_fetch_add(&ctr[0], extra, __ATOMIC_RELAXED);
        if (k + extra > d->ovf_max) extra = 0;
        else first = d->ovf_first + k;
    }
    kr_vary_t *nv = (kr_vary_t *)(uintptr_t)d->ovf_vary + va;
    int32_t x[3], y[3];
    float z[3];
    uint32_t c0 = in3[0]->rgba, c1 = in3[1]->rgba, c2 = in3[2]->rgba, st0 = KR_TRI_CULLED;
    for (int k = 0; k < n; k++) {
        const float *b = buf[cur][k];
#define MIX(p0, p1, p2) KR_FMA(b[2], p2, KR_FMA(b[1], p1, b[0] * (p0)))
        float iw = 1.0f / MIX(v[0].w, v[1].w, v[2].w);
        int q = k < 2 ? k : 2;
        if (k > 2) { x[1] = x[2]; y[1] = y[2]; z[1] = z[2]; }
        x[q] = kr_sx(d, MIX(v[0].x, v[1].x, v[2].x) * iw);
        y[q] = kr_sy(d, MIX(v[0].y, v[1].y, v[2].y) * iw);
        z[q] = MIX(v[0].z, v[1].z, v[2].z) * iw;
        nv[k].iw = iw;
        nv[k].u = MIX(in3[0]->u, in3[1]->u, in3[2]->u);
        nv[k].v = MIX(in3[0]->v, in3[1]->v, in3[2]->v);
        nv[k].rgba = kr_pk8 (MIX(kr_up8(c0, 0), kr_up8(c1, 0), kr_up8(c2, 0)), MIX(kr_up8(c0, 1), kr_up8(c1, 1), kr_up8(c2, 1))) |
                     kr_pk8h(MIX(kr_up8(c0, 2), kr_up8(c1, 2), kr_up8(c2, 2)), MIX(kr_up8(c0, 3), kr_up8(c1, 3), kr_up8(c2, 3)));
#undef MIX
        uint32_t j = k - 2;
        if (k >= 2 && j <= extra) {
            kr_tri_t *o = j ? (kr_tri_t *)(uintptr_t)d->tri_base + (first + j - 1) : t;
            uint32_t st = emit(d, o, x, y, z, (uint32_t)(uintptr_t)nv, (uint32_t)(uintptr_t)(nv + k - 1), (uint32_t)(uintptr_t)(nv + k));
            if (j) o->state = st; else st0 = st;
        }
    }
    t->user[1] = first;
    t->state = st0 | KR_TRI_CHAIN(extra);
}

KR_KERNEL {
    const kr_draw_t *d = (const kr_draw_t *)kr_args();
    uint32_t i = kr_gtid();
    if (i >= d->ntris) return;
    const uint32_t *idx = (const uint32_t *)(uintptr_t)d->idx + 3 * i;
    uint32_t i0 = idx[0], i1 = idx[1], i2 = idx[2];
    const kr_vpos_t *vp = (const kr_vpos_t *)(uintptr_t)d->vpos;
    const kr_vpos_t *p0 = vp + i0, *p1 = vp + i1, *p2 = vp + i2;
    kr_tri_t *t = (kr_tri_t *)(uintptr_t)d->tri_out + i;
    uint32_t o0 = p0->oc, o1 = p1->oc, o2 = p2->oc;
    if (o0 & o1 & o2 & KR_OC_REJECT) { t->state = KR_TRI_CULLED; return; }
    uint32_t planes = KR_OC_CLIP(o0 | o1 | o2);
    if (planes) { clipped(d, t, idx, planes); return; }
    const int32_t x[3] = { p0->x, p1->x, p2->x }, y[3] = { p0->y, p1->y, p2->y };
    const float z[3] = { p0->z, p1->z, p2->z };
    const uint32_t va = d->vary;
    t->state = emit(d, t, x, y, z, va + 16 * i0, va + 16 * i1, va + 16 * i2);
}
