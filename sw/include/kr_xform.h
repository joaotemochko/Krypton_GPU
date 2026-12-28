/* kr_xform.h — transformação de vértices compartilhada por g_vs e pelo recorte em g_setup */
#ifndef KR_XFORM_H
#define KR_XFORM_H
#include "kr_gfx.h"

typedef struct { float x, y, z, w; } kr_clip_t;

static inline kr_clip_t kr_xform(const kr_draw_t *d, const kr_vtx_t *in) {
    const float *m = d->mvp;
    float x = in->x, y = in->y, z = in->z;
    kr_clip_t c;
    c.x = KR_FMA(m[0], x, KR_FMA(m[4], y, KR_FMA(m[8],  z, m[12])));
    c.y = KR_FMA(m[1], x, KR_FMA(m[5], y, KR_FMA(m[9],  z, m[13])));
    c.z = KR_FMA(m[2], x, KR_FMA(m[6], y, KR_FMA(m[10], z, m[14])));
    c.w = KR_FMA(m[3], x, KR_FMA(m[7], y, KR_FMA(m[11], z, m[15])));
    return c;
}
/* coordenada normalizada -> tela em 24.8 */
static inline int32_t kr_fix8(float f) {
    float s = f * 256.0f;
    return (int32_t)(s >= 0.0f ? s + 0.5f : s - 0.5f);
}
static inline int32_t kr_sx(const kr_draw_t *d, float nx) { return kr_fix8((nx * 0.5f + 0.5f) * d->vp_w + d->vp_x); }
static inline int32_t kr_sy(const kr_draw_t *d, float ny) { return kr_fix8((0.5f - ny * 0.5f) * d->vp_h + d->vp_y); }

#endif
