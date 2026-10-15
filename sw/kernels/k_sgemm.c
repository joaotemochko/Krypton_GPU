/* C = A * B (n x n), com blocos 8x8 em memória compartilhada.
 * workgroup = 64 threads (8x8); grupo g calcula o bloco (g / (n/8), g % (n/8)). */
#include "kr.h"
#define TS 8
typedef struct { uint32_t n; const float *a, *b; float *c; } args_t;
KR_KERNEL {
    const args_t *g = (const args_t *)kr_args();
    uint32_t n = g->n, nb = n / TS;
    uint32_t grp = kr_group(), lt = kr_ltid();
    uint32_t by = grp / nb, bx = grp % nb, ty = lt / TS, tx = lt % TS;
    float *sa = (float *)kr_smem();
    float *sb = sa + TS * TS;
    uint32_t row = by * TS + ty, col = bx * TS + tx;
    float acc = 0.0f;
    for (uint32_t k0 = 0; k0 < n; k0 += TS) {
        sa[ty * TS + tx] = g->a[row * n + k0 + tx];
        sb[ty * TS + tx] = g->b[(k0 + ty) * n + col];
        kr_barrier();
        for (uint32_t k = 0; k < TS; k++) acc = acc + sa[ty * TS + k] * sb[k * TS + tx];
        kr_barrier();
    }
    g->c[row * n + col] = acc;
}
