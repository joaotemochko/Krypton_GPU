/* LR/SC: contador com contenção entre todas as threads (de todos os núcleos), SC sem
 * reserva e SC após escrita de outra palavra da mesma linha. Autoverificável. */
#include "kr.h"

uint32_t tohost[512];
uint32_t counter __attribute__((aligned(64)));
uint32_t seen[16] __attribute__((aligned(64)));
struct { uint32_t a, b, pad[14]; } priv[512] __attribute__((aligned(64)));

static inline uint32_t lr(uint32_t *p) {
    uint32_t r; __asm__ volatile("lr.w %0, (%1)" : "=r"(r) : "r"(p) : "memory"); return r;
}
static inline uint32_t sc(uint32_t *p, uint32_t v) {
    uint32_t r; __asm__ volatile("sc.w %0, %2, (%1)" : "=&r"(r) : "r"(p), "r"(v) : "memory"); return r;
}

KR_KERNEL {
    uint32_t id = kr_gtid();
    int ok = 1;
    if (sc(&priv[id].a, 7) == 0) ok = 0;                 /* sem reserva: falha e não escreve */
    if (*(volatile uint32_t *)&priv[id].a != 0) ok = 0;
    for (;;) {                                           /* sem contenção: acaba conseguindo */
        uint32_t v = lr(&priv[id].a);
        if (sc(&priv[id].a, v + 11) == 0) break;
    }
    if (sc(&priv[id].a, 99) == 0) ok = 0;                /* a reserva já foi consumida */
    lr(&priv[id].a);
    __atomic_fetch_add(&priv[id].b, 1, __ATOMIC_RELAXED);
    if (sc(&priv[id].a, 55) == 0) ok = 0;                /* escrita na linha cancela */
    __sync_synchronize();
    if (*(volatile uint32_t *)&priv[id].a != 11) ok = 0;

    uint32_t v;
    do v = lr(&counter); while (sc(&counter, v + 1));    /* cada valor é visto uma única vez */
    uint32_t bit = 1u << (v % 32);
    if (__atomic_fetch_or(&seen[v / 32], bit, __ATOMIC_RELAXED) & bit) ok = 0;
    tohost[id] = ok ? 1 : 2;
}
