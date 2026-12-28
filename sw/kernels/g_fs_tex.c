/* FS de teste de textura: cor = texel com LOD automático (u,v interpolados linearmente) */
#include "kr.h"
#include "kr_gfx.h"
KR_KERNEL {
    for (;;) {
        uint32_t f = kr_frag();
        if (f & KR_FRAG_DONE) break;
        if (!(f & KR_FRAG_VALID)) continue;
        const kr_tri_t *t = (const kr_tri_t *)kr_frag_tri();
        const kr_plane_t *a = (const kr_plane_t *)t->user[0];
        float l1 = kr_frag_l1(), l2 = kr_frag_l2();
        float u = KR_FMA(l2, a->du2, KR_FMA(l1, a->du1, a->u0));
        float v = KR_FMA(l2, a->dv2, KR_FMA(l1, a->dv1, a->v0));
        kr_rop(f, kr_tex(u, v, (const void *)a->tex));
    }
}
