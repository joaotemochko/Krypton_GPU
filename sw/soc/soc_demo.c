/*
 * Demonstração do Alchemist RV SoC: a CPU RV64 (Nebula ou Supernova) controla a GPU Krypton.
 * Envia um vecadd e um histograma com atômicas, espera pela IRQ e confere os resultados.
 */
#include <stdint.h>
#include "krypton_drv.h"
#ifndef KR_CPU_NAME
#define KR_CPU_NAME "CPU"
#endif

#pragma GCC optimize("no-tree-loop-distribute-patterns")

#define UART ((volatile uint8_t *)0x10000000UL)
#define FINISHER ((volatile uint32_t *)0x100000UL)

static void putc_(char c) { UART[0] = (uint8_t)c; }
static void puts_(const char *s) { while (*s) putc_(*s++); }
static void putu(uint64_t v) { char b[24]; int n = 0; do { b[n++] = '0' + v % 10; v /= 10; } while (v); while (n) putc_(b[--n]); }
static void puth(uint32_t v) { for (int i = 7; i >= 0; i--) putc_("0123456789abcdef"[(v >> (4 * i)) & 15]); }
static uint64_t rdcycle(void) { uint64_t c; __asm__ volatile("rdcycle %0" : "=r"(c)); return c; }

void *memset(void *d, int c, unsigned long n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }
void *memcpy(void *d, const void *s, unsigned long n) { unsigned char *p = d; const unsigned char *q = s; while (n--) *p++ = *q++; return d; }

void soc_exit(int code) { *FINISHER = code ? (0x3333u | ((uint32_t)code << 16)) : 0x5555u; for (;;) ; }

void soc_trap(uint64_t cause, uint64_t epc, uint64_t tval) {
    puts_("\r\n[CPU] TRAP mcause="); puth((uint32_t)cause); puts_(" mepc="); puth((uint32_t)epc);
    puts_(" mtval="); puth((uint32_t)tval); puts_("\r\n");
    soc_exit(9);
}

#define KPC_VECADD 0x01000000u   /* k_vecadd.elf (carregado pelo boot) */
#define KPC_HIST   0x01400000u   /* k_hist.elf */
#define N 2048

int main(void) {
    kr_dev_t gpu;
    int errors = 0;
    puts_("\r\n[CPU] Alchemist RV SoC: " KR_CPU_NAME " RV64 + GPU Krypton\r\n");
    if (kr_init(&gpu, 0x00100000, 4096, 0x00180000)) { puts_("[CPU] GPU não encontrada\r\n"); soc_exit(2); }
    uint32_t cfg = kr_rd(KR_REG_CONFIG);
    puts_("[CPU] Krypton: "); putu(cfg & 255); puts_(" núcleos x "); putu((cfg >> 8) & 255);
    puts_(" warps x "); putu((cfg >> 16) & 255); puts_(" threads\r\n");
    uint32_t maxg = ((cfg >> 8) & 255) * ((cfg >> 16) & 255);

    /* ---- vecadd ---- */
    uint32_t va_a = 0x02000000, va_b = va_a + 4 * N, va_c = va_b + 4 * N, va_args = va_c + 4 * N;
    float *a = kr_ptr(va_a), *b = kr_ptr(va_b), *c = kr_ptr(va_c);
    for (int i = 0; i < N; i++) { a[i] = (float)i * 0.5f; b[i] = (float)(N - i) * 0.25f; c[i] = -1.0f; }
    volatile uint32_t *args = kr_ptr(va_args);
    float s = 3.0f;
    args[0] = N; args[1] = *(uint32_t *)&s; args[2] = va_a; args[3] = va_b; args[4] = va_c;
    uint64_t t0 = rdcycle();
    kr_dispatch(&gpu, KPC_VECADD, va_args, N / maxg, maxg);

    /* ---- histograma com atômicas (no mesmo lote de comandos) ---- */
    uint32_t va_in = 0x02100000, va_h = va_in + 4 * N, va_args2 = va_h + 256;
    uint32_t *in = kr_ptr(va_in), *h = kr_ptr(va_h), ref[64] = {0};
    for (int i = 0; i < N; i++) { uint32_t v = (uint32_t)(i * 2654435761u) >> 7; in[i] = v; ref[v & 63]++; }
    for (int i = 0; i < 64; i++) h[i] = 0;
    volatile uint32_t *args2 = kr_ptr(va_args2);
    args2[0] = N; args2[1] = va_in; args2[2] = va_h;
    kr_dispatch(&gpu, KPC_HIST, va_args2, N / maxg, maxg);

    uint32_t seq = kr_fence(&gpu);
    int r = kr_wait(&gpu, seq);
    uint64_t t1 = rdcycle();
    if (r) { puts_("[CPU] erro da GPU, IRQ_STATUS="); puth(-r); puts_("\r\n"); soc_exit(3); }

    for (int i = 0; i < N; i++) {
        volatile float m = s * b[i];
        float e = a[i] + m;
        if (c[i] != e) { if (errors < 4) { puts_("  vecadd erro em "); putu(i); puts_("\r\n"); } errors++; }
    }
    for (int i = 0; i < 64; i++) if (h[i] != ref[i]) errors++;
    puts_("[CPU] vecadd + histograma ("); putu(N); puts_(" elementos) concluídos em ");
    putu(t1 - t0); puts_(" ciclos da CPU; GPU executou "); putu(kr_rd(KR_REG_PERF(KR_PERF_INSTRS)));
    puts_(" instruções de warp\r\n");
    puts_(errors ? "[CPU] RESULTADO: FALHOU\r\n" : "[CPU] RESULTADO: OK (resultados conferidos pela CPU)\r\n");
    return errors ? 1 : 0;
}
