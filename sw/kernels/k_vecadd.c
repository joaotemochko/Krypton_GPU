/* c[i] = a[i] + s * b[i] */
#include "kr.h"
typedef struct { uint32_t n; float s; const float *a, *b; float *c; } args_t;
KR_KERNEL {
    const args_t *g = (const args_t *)kr_args();
    uint32_t i = kr_gtid();
    if (i < g->n) g->c[i] = g->a[i] + g->s * g->b[i];
}
