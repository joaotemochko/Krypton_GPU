/* Vertex shader: clip = MVP * pos, códigos de recorte, divisão de perspectiva e viewport */
#include "kr.h"
#include "kr_gfx.h"
#include "kr_xform.h"

KR_KERNEL {
    const kr_draw_t *d = (const kr_draw_t *)kr_args();
    uint32_t i = kr_gtid();
    if (i >= d->nverts) return;
    const kr_vtx_t *in = (const kr_vtx_t *)(uintptr_t)d->vin + i;
    kr_vpos_t *p = (kr_vpos_t *)(uintptr_t)d->vpos + i;
    kr_vary_t *a = (kr_vary_t *)(uintptr_t)d->vary + i;
    kr_clip_t c = kr_xform(d, in);
    float x = c.x, y = c.y, z = c.z, w = c.w, g = KR_GUARD * w;
    p->oc = (uint32_t)(x > w) | (uint32_t)(x < -w) << 1 | (uint32_t)(y > w) << 2 | (uint32_t)(y < -w) << 3 |
            (uint32_t)(z < 0.0f) << 4 | (uint32_t)(z > w) << 5 |
            (uint32_t)(z < 0.0f) << 8 | (uint32_t)(x > g) << 9 | (uint32_t)(x < -g) << 10 |
            (uint32_t)(y > g) << 11 | (uint32_t)(y < -g) << 12;
    float iw = 1.0f / w;
    p->x = kr_sx(d, x * iw); p->y = kr_sy(d, y * iw); p->z = z * iw;
    a->iw = iw; a->u = in->u; a->v = in->v; a->rgba = in->rgba;
}
