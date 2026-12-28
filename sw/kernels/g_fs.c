/* Fragment shader: interpolação com correção de perspectiva, textura, alpha test. */
#include "kr.h"
#include "kr_gfx.h"

KR_KERNEL {
    for (;;) {
        uint32_t f = kr_frag(), c;
        if (f & KR_FRAG_DONE) break;
        if (!(f & KR_FRAG_VALID)) continue;
        int keep = kr_fs_shade((const kr_tri_t *)kr_frag_tri(), kr_frag_l1(), kr_frag_l2(), &c);
        kr_rop(keep ? f : f & ~KR_FRAG_COVERED, c);     /* um só KR.ROP: o quad sai junto */
    }
}
