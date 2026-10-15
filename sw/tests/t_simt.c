/* Divergência pesada: cada thread segue um caminho diferente. A referência é o
 * mesmo código executado no host thread a thread. */
#include "kr.h"
#include <math.h>

#define K 16
#define MAXT 512
uint32_t kr_out[MAXT * K];

static uint32_t fbits(float f) { uint32_t u; __builtin_memcpy(&u, &f, 4); return u; }

static uint32_t collatz(uint32_t n) {
    uint32_t s = 0;
    while (n != 1) { n = (n & 1) ? 3 * n + 1 : n / 2; s++; }
    return s;
}
static __attribute__((noinline)) int fib(int n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); }

static uint32_t f0(uint32_t x) { return x * 7 + 1; }
static uint32_t f1(uint32_t x) { return x ^ 0xA5A5A5A5u; }
static uint32_t f2(uint32_t x) { return (x << 3) | (x >> 29); }
static uint32_t f3(uint32_t x) { return x * x - 3; }
typedef uint32_t (*fn_t)(uint32_t);
static fn_t const fns[4] = {f0, f1, f2, f3};

static __attribute__((noinline)) uint32_t sw(uint32_t x) {
    switch (x % 11) {
    case 0: return x + 100;
    case 1: return x * 3;
    case 2: return x - 7;
    case 3: return ~x;
    case 4: return x >> 2;
    case 5: return x << 5;
    case 6: return x * x;
    case 7: return x ^ 0x1234;
    case 8: return x | 0xF0;
    case 9: return x & 0x0F0F;
    default: return 0xDEAD;
    }
}

static __attribute__((noinline)) uint32_t search(const uint32_t *v, int n, uint32_t key) {
    for (int i = 0; i < n; i++) {
        if (v[i] == key) return i;
        if (v[i] > key) break;
    }
    return 0xFFFFFFFF;
}

KR_KERNEL {
    uint32_t id = kr_gtid();
    uint32_t *o = &kr_out[id * K];
    o[0] = collatz(id + 1);
    o[1] = fib(id % 16);
    o[2] = fns[id & 3](id);
    o[3] = sw(id * 13);
    /* vetor na pilha com índices dependentes da thread */
    volatile uint32_t arr[32];
    for (int i = 0; i < 32; i++) arr[i] = i * id ^ 0x55;
    uint32_t acc = 0;
    for (int i = 0; i < 32; i++) acc += arr[(i * (id + 1)) & 31];
    o[4] = acc;
    /* ponto flutuante */
    float x = (float)id * 0.37f + 1.0f;
    float y = sqrtf(x) / (x + 3.0f);
    o[5] = fbits(y);
    float z = 0.0f;
    for (int i = 0; i < (int)(id % 7); i++) z = z * 1.5f + x / (float)(i + 1);
    o[6] = fbits(z);
    /* inteiros com sinal */
    int32_t a = (int32_t)(id * 2654435761u);
    int32_t b = (int32_t)(id % 13) - 6;
    o[7] = b ? (uint32_t)(a / b) : 0;
    o[8] = b ? (uint32_t)(a % b) : 0;
    o[9] = (uint32_t)(((int64_t)a * b) >> 32);
    o[10] = fbits(fminf(x, 3.0f)) ^ (uint32_t)(x > 2.5f) ^ ((uint32_t)(int32_t)(y * -1000.0f) << 1);
    /* laço com saídas antecipadas */
    uint32_t v[20];
    for (int i = 0; i < 20; i++) v[i] = i * 3 + (id & 1);
    o[11] = search(v, 20, id % 40);
    /* divergência aninhada */
    uint32_t r = 0;
    for (uint32_t i = 0; i < (id & 15); i++) {
        if (i & 1) {
            if (i % 3 == 0) r += i * 5; else r ^= i;
        } else {
            r = r * 3 + 1;
            if (r > 1000) { r -= 999; continue; }
        }
        if (r == 77) break;
    }
    o[12] = r;
    o[13] = (uint32_t)(int32_t)(x * 1000.0f) + (uint32_t)lrintf(x * 3.3f);
    o[14] = fbits(fmaxf(-x, (float)(int32_t)(id - 20)));
    o[15] = 0xC0FFEE00u | (id & 0xFF);
}
