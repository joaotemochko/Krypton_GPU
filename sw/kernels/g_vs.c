/* Vertex shader: clip = MVP * pos */
#include "kr.h"
#include "kr_gfx.h"

KR_KERNEL {
    const kr_draw_t *d = (const kr_draw_t *)kr_args();
    uint32_t i = kr_gtid();
    if (i >= d->nverts) return;
    const kr_vtx_t *in = (const kr_vtx_t *)d->vin + i;
    kr_vout_t *o = (kr_vout_t *)d->vout + i;
    const float *m = d->mvp;
    float x = in->x, y = in->y, z = in->z;
    o->x = m[0] * x + m[4] * y + m[8]  * z + m[12];
    o->y = m[1] * x + m[5] * y + m[9]  * z + m[13];
    o->z = m[2] * x + m[6] * y + m[10] * z + m[14];
    o->w = m[3] * x + m[7] * y + m[11] * z + m[15];
    o->u = in->u; o->v = in->v; o->rgba = in->rgba;
}
