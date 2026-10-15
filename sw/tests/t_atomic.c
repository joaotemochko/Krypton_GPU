/* Atômicas com contenção entre todas as threads. Autoverificável. */
#include "kr.h"

uint32_t tohost[512];
uint32_t counter, maxv = 0, minv = 0xFFFFFFFF, xorv;
uint32_t bitmap[16];

static inline uint32_t amomaxu(uint32_t *p, uint32_t v) {
    uint32_t r; __asm__ volatile("amomaxu.w %0, %2, (%1)" : "=r"(r) : "r"(p), "r"(v) : "memory"); return r;
}
static inline uint32_t amominu(uint32_t *p, uint32_t v) {
    uint32_t r; __asm__ volatile("amominu.w %0, %2, (%1)" : "=r"(r) : "r"(p), "r"(v) : "memory"); return r;
}

KR_KERNEL {
    uint32_t id = kr_gtid(), n = kr_gsize();
    uint32_t old = __atomic_fetch_add(&counter, 1, __ATOMIC_RELAXED);
    __atomic_fetch_or(&bitmap[old / 32], 1u << (old % 32), __ATOMIC_RELAXED);
    amomaxu(&maxv, id * 3);
    amominu(&minv, id + 5);
    __atomic_fetch_xor(&xorv, id * 0x9E3779B9u, __ATOMIC_RELAXED);
    __sync_synchronize();
    kr_barrier();
    __sync_synchronize();
    int ok = (*(volatile uint32_t *)&counter == n) && (*(volatile uint32_t *)&maxv == (n - 1) * 3) &&
             (*(volatile uint32_t *)&minv == 5);
    uint32_t x = 0;
    for (uint32_t i = 0; i < n; i++) {
        x ^= i * 0x9E3779B9u;
        if (!((((volatile uint32_t *)bitmap)[i / 32] >> (i % 32)) & 1)) ok = 0;
    }
    if (*(volatile uint32_t *)&xorv != x) ok = 0;
    tohost[id] = ok ? 1 : 2;
}
