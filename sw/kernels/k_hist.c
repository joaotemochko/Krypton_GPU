/* histograma de 64 classes com atômicas globais */
#include "kr.h"
typedef struct { uint32_t n; const uint32_t *in; uint32_t *hist; } args_t;
KR_KERNEL {
    const args_t *g = (const args_t *)kr_args();
    uint32_t i = kr_gtid();
    if (i < g->n) __atomic_fetch_add(&g->hist[g->in[i] & 63], 1, __ATOMIC_RELAXED);
}
