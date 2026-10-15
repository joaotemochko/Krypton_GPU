/* Shaders compilados para o host (modelo de referência). O espaço de endereços
 * virtual da GPU é espelhado no processo nos mesmos endereços, então os ponteiros
 * de 32 bits dos kernels funcionam diretamente. */
#define KR_HOST 1
#include <fenv.h>
#include <math.h>
#include <stdint.h>
#include "kr.h"
#include "kr_gfx.h"

uint32_t kr_host_gtid, kr_host_nthreads, kr_host_args;

#define kr_main kr_main_vs
#include "../../sw/kernels/g_vs.c"
#undef kr_main
#define kr_main kr_main_setup
#include "../../sw/kernels/g_setup.c"
#undef kr_main

void host_run_vs(uint32_t args, uint32_t n) {
    kr_host_args = args; kr_host_nthreads = n;
    for (uint32_t t = 0; t < n; t++) { kr_host_gtid = t; kr_main_vs(); }
}
void host_run_setup(uint32_t args, uint32_t n) {
    kr_host_args = args; kr_host_nthreads = n;
    for (uint32_t t = 0; t < n; t++) { kr_host_gtid = t; kr_main_setup(); }
}

/* ---- amostrador de referência (mesmo algoritmo da TMU, nível 0) ---- */
#define BAR(x) __asm__ volatile("" : "+m"(x))

static int wrapc(int i, int sz, int m) {
    if (m == 1) return i < 0 ? 0 : (i >= sz ? sz - 1 : i);
    if (m == 2) { int k = i & (2 * sz - 1); return k >= sz ? 2 * sz - 1 - k : k; }
    return i & (sz - 1);
}
static int32_t floor_rdn(float r) {
    double f = floor((double)r);
    if (f >= 2147483647.0) return 2147483647;
    if (f <= -2147483648.0) return (int32_t)0x80000000;
    return (int32_t)f;
}
static uint32_t lerp4(uint32_t a, uint32_t b, uint32_t f) {
    uint32_t o = 0;
    for (int c = 0; c < 4; c++) {
        uint32_t x = (a >> (8 * c)) & 255, y = (b >> (8 * c)) & 255;
        o |= (((x * (256 - f) + y * f + 128) >> 8) & 255) << (8 * c);
    }
    return o;
}

uint32_t kr_tex(float u, float v, const void *desc) {
    const kr_tex_t *d = (const kr_tex_t *)desc;
    int lw = d->cfg & 15, lh = (d->cfg >> 4) & 15, wu = (d->cfg >> 12) & 3, wv = (d->cfg >> 14) & 3;
    int bil = (d->cfg >> 16) & 1;
    int wl = 1 << lw, hl = 1 << lh;
    float su_f, sv_f;
    float scu = (float)(wl * 256), scv = (float)(hl * 256);
    fesetround(FE_DOWNWARD);
    BAR(u); BAR(v); BAR(scu); BAR(scv);
    if (bil) { su_f = fmaf(u, scu, -128.0f); sv_f = fmaf(v, scv, -128.0f); }
    else     { su_f = u * scu; sv_f = v * scv; }
    BAR(su_f); BAR(sv_f);
    fesetround(FE_TONEAREST);
    int32_t su = floor_rdn(su_f), sv = floor_rdn(sv_f);
    int x0 = su >> 8, y0 = sv >> 8;
    uint32_t fx = bil ? (su & 255) : 0, fy = bil ? (sv & 255) : 0;
    int x1 = wrapc(x0 + 1, wl, wu), y1 = wrapc(y0 + 1, hl, wv);
    x0 = wrapc(x0, wl, wu); y0 = wrapc(y0, hl, wv);
    const uint32_t *tx = (const uint32_t *)(uintptr_t)(d->base + d->level_off[0]);
    uint32_t t00 = tx[y0 * wl + x0], t10 = tx[y0 * wl + x1], t01 = tx[y1 * wl + x0], t11 = tx[y1 * wl + x1];
    return lerp4(lerp4(t00, t10, fx), lerp4(t01, t11, fx), fy);
}

int host_fs_shade(uint32_t attr, float l1, float l2, uint32_t *out) {
    return kr_fs_shade((const kr_attr_t *)(uintptr_t)attr, l1, l2, out);
}
