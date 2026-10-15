/* Fragment shader: interpolação com correção de perspectiva, textura, alpha test. */
#include "kr.h"
#include "kr_gfx.h"

KR_KERNEL {
    for (;;) {
        uint32_t f = kr_frag();
        if (f & KR_FRAG_DONE) break;
        if (!(f & KR_FRAG_VALID)) continue;
        const kr_tri_t *t = (const kr_tri_t *)kr_frag_tri();
        const kr_attr_t *a = (const kr_attr_t *)t->user[0];
        uint32_t c = 0;
        if (kr_fs_shade(a, kr_frag_l1(), kr_frag_l2(), &c)) kr_rop(f, c);
        else kr_discard(f);
    }
}
