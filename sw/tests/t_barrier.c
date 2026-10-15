/* Barreiras + memória compartilhada (redução em árvore) + ballot. Autoverificável. */
#include "kr.h"

uint32_t tohost[512];

KR_KERNEL {
    uint32_t lt = kr_ltid(), n = kr_gsize();
    volatile uint32_t *sm = (volatile uint32_t *)kr_smem();
    int ok = 1;
    for (uint32_t round = 0; round < 3; round++) {
        sm[lt] = lt * (round + 1) + 1;
        kr_barrier();
        for (uint32_t s = n / 2; s > 0; s >>= 1) {
            if (lt < s) sm[lt] += sm[lt + s];
            kr_barrier();
        }
        uint32_t expect = (round + 1) * (n * (n - 1) / 2) + n;
        if (sm[0] != expect) ok = 0;
        kr_barrier();
    }
    /* ballot: lanes ímpares */
    uint32_t nt = kr_nt();
    uint32_t full = nt == 32 ? 0xFFFFFFFFu : ((1u << nt) - 1);
    if (kr_ballot(kr_tid() & 1) != (0xAAAAAAAAu & full)) ok = 0;
    /* ballot dentro de um ramo divergente: só lanes < 3 participam */
    if (kr_tid() < 3) {
        if (kr_ballot(1) != 7u) ok = 0;
    }
    tohost[kr_gtid()] = ok ? 1 : 2;
}
