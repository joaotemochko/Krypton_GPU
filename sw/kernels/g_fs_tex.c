/* FS de teste de textura: cor = texel com LOD automático (u,v interpolados linearmente) */
#include "kr.h"
#include "kr_gfx.h"
KR_KERNEL {
    for (;;) {
        uint32_t f = kr_frag();
        if (f & KR_FRAG_DONE) break;
        if (!(f & KR_FRAG_VALID)) continue;
        const kr_tri_t *t = (const kr_tri_t *)kr_frag_tri();
        const kr_attr_t *a = (const kr_attr_t *)t->user[0];
        float l1 = kr_frag_l1(), l2 = kr_frag_l2(), l0 = 1.0f - l1 - l2;
        float u = l0 * a->uw[0] + l1 * a->uw[1] + l2 * a->uw[2];
        float v = l0 * a->vw[0] + l1 * a->vw[1] + l2 * a->vw[2];
        kr_rop(f, kr_tex(u, v, (const void *)a->tex));
    }
}
