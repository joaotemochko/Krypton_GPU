/* Setup de primitivas: recorte no plano near (z >= 0), divisão de perspectiva,
 * viewport, conversão para ponto fixo 24.8, culling e registros de triângulo.
 * O triângulo de entrada i gera os slots 2i e 2i+1 (ordem das primitivas preservada). */
#include "kr.h"
#include "kr_gfx.h"

typedef struct { float x, y, z, w, u, v, c[4]; } cv_t;

static void lerp_v(cv_t *o, const cv_t *a, const cv_t *b, float t) {
    o->x = a->x + (b->x - a->x) * t; o->y = a->y + (b->y - a->y) * t;
    o->z = a->z + (b->z - a->z) * t; o->w = a->w + (b->w - a->w) * t;
    o->u = a->u + (b->u - a->u) * t; o->v = a->v + (b->v - a->v) * t;
    for (int k = 0; k < 4; k++) o->c[k] = a->c[k] + (b->c[k] - a->c[k]) * t;
}

static int32_t to_fix(float f) {
    float s = f * 256.0f;
    if (s > 1.0e9f) s = 1.0e9f;
    if (s < -1.0e9f) s = -1.0e9f;
    return (int32_t)(s >= 0.0f ? s + 0.5f : s - 0.5f);
}

static void emit(const kr_draw_t *d, uint32_t slot, const cv_t *p0, const cv_t *p1, const cv_t *p2) {
    kr_tri_t *t = (kr_tri_t *)d->tri_out + slot;
    kr_attr_t *a = (kr_attr_t *)d->attr_out + slot;
    const cv_t *p[3] = {p0, p1, p2};
    int32_t fx[3], fy[3];
    float zs[3];
    for (int k = 0; k < 3; k++) {
        float iw = 1.0f / p[k]->w;
        float nx = p[k]->x * iw, ny = p[k]->y * iw;
        zs[k] = p[k]->z * iw;
        fx[k] = to_fix((nx * 0.5f + 0.5f) * d->vp_w + d->vp_x);
        fy[k] = to_fix((0.5f - ny * 0.5f) * d->vp_h + d->vp_y);
        a->iw[k] = iw;
        a->uw[k] = p[k]->u * iw;
        a->vw[k] = p[k]->v * iw;
        for (int c = 0; c < 4; c++) a->cw[k][c] = p[k]->c[c] * iw;
    }
    int64_t area = (int64_t)(fx[1] - fx[0]) * (fy[2] - fy[0]) - (int64_t)(fy[1] - fy[0]) * (fx[2] - fx[0]);
    uint32_t culled = (area == 0) || (d->cull == KR_CULL_BACK && area > 0);
    t->x0 = fx[0]; t->y0 = fy[0]; t->x1 = fx[1]; t->y1 = fy[1]; t->x2 = fx[2]; t->y2 = fy[2];
    t->z0 = zs[0]; t->z1 = zs[1]; t->z2 = zs[2];
    t->inv_area = culled ? 0.0f : 1.0f / kr_i64_to_f(area);
    t->state = d->rop_state | (culled ? KR_TRI_CULLED : 0);
    t->user[0] = (uint32_t)(uintptr_t)a;
    a->tex = d->tex;
    a->alpha_test = d->alpha_test;
}

static void cull_slot(const kr_draw_t *d, uint32_t slot) {
    kr_tri_t *t = (kr_tri_t *)d->tri_out + slot;
    t->state = KR_TRI_CULLED;
}

KR_KERNEL {
    const kr_draw_t *d = (const kr_draw_t *)kr_args();
    uint32_t i = kr_gtid();
    if (i >= d->ntris) return;
    const uint32_t *idx = (const uint32_t *)d->idx + 3 * i;
    const kr_vout_t *vo = (const kr_vout_t *)d->vout;
    cv_t v[3];
    for (int k = 0; k < 3; k++) {
        const kr_vout_t *s = &vo[idx[k]];
        v[k].x = s->x; v[k].y = s->y; v[k].z = s->z; v[k].w = s->w; v[k].u = s->u; v[k].v = s->v;
        for (int c = 0; c < 4; c++) v[k].c[c] = kr_unorm8(s->rgba, 8 * c);
    }
    /* recorte Sutherland-Hodgman no plano z >= 0 */
    cv_t poly[4];
    int n = 0;
    for (int k = 0; k < 3; k++) {
        const cv_t *a = &v[k], *b = &v[(k + 1) % 3];
        int ina = a->z >= 0.0f, inb = b->z >= 0.0f;
        if (ina) poly[n++] = *a;
        if (ina != inb) lerp_v(&poly[n++], a, b, a->z / (a->z - b->z));
    }
    if (n < 3) { cull_slot(d, 2 * i); cull_slot(d, 2 * i + 1); return; }
    emit(d, 2 * i, &poly[0], &poly[1], &poly[2]);
    if (n == 4) emit(d, 2 * i + 1, &poly[0], &poly[2], &poly[3]);
    else cull_slot(d, 2 * i + 1);
}
