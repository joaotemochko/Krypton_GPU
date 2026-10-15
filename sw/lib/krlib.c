/* Rotinas mínimas de biblioteca para kernels (sem libc/libgcc).
 * Compilar com -fno-tree-loop-distribute-patterns: senão o GCC troca os laços
 * de memset/memcpy por chamadas a eles mesmos. */
#pragma GCC optimize("no-tree-loop-distribute-patterns")
#include <stddef.h>
#include <stdint.h>

void *memcpy(void *d, const void *s, size_t n) {
    uint8_t *dd = d; const uint8_t *ss = s;
    if ((((uintptr_t)d | (uintptr_t)s | n) & 3) == 0) {
        for (size_t i = 0; i < n; i += 4) *(uint32_t *)(dd + i) = *(const uint32_t *)(ss + i);
        return d;
    }
    for (size_t i = 0; i < n; i++) dd[i] = ss[i];
    return d;
}

void *memset(void *d, int c, size_t n) {
    uint8_t *dd = d;
    for (size_t i = 0; i < n; i++) dd[i] = (uint8_t)c;
    return d;
}

void *memmove(void *d, const void *s, size_t n) {
    uint8_t *dd = d; const uint8_t *ss = s;
    if (dd < ss) for (size_t i = 0; i < n; i++) dd[i] = ss[i];
    else for (size_t i = n; i > 0; i--) dd[i - 1] = ss[i - 1];
    return d;
}

/* divisão de 64 bits (usada pelo GCC em RV32) */
uint64_t __udivmoddi4(uint64_t n, uint64_t d, uint64_t *r) {
    uint64_t q = 0, rem = 0;
    for (int i = 63; i >= 0; i--) {
        rem = (rem << 1) | ((n >> i) & 1);
        if (rem >= d) { rem -= d; q |= 1ull << i; }
    }
    if (r) *r = rem;
    return q;
}
uint64_t __udivdi3(uint64_t n, uint64_t d) { return __udivmoddi4(n, d, 0); }
uint64_t __umoddi3(uint64_t n, uint64_t d) { uint64_t r; __udivmoddi4(n, d, &r); return r; }
int64_t __divdi3(int64_t a, int64_t b) {
    int neg = (a < 0) ^ (b < 0);
    uint64_t q = __udivdi3(a < 0 ? -(uint64_t)a : a, b < 0 ? -(uint64_t)b : b);
    return neg ? -(int64_t)q : (int64_t)q;
}
int64_t __moddi3(int64_t a, int64_t b) {
    uint64_t r = __umoddi3(a < 0 ? -(uint64_t)a : a, b < 0 ? -(uint64_t)b : b);
    return a < 0 ? -(int64_t)r : (int64_t)r;
}
