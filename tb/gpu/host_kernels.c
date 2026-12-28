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

/* ---- amostrador de referência (mesma semântica da TMU) ---- */
static int wrapc(int64_t i, int sz, int m) {
    if (m == 1) return i < 0 ? 0 : (i >= sz ? sz - 1 : (int)i);
    if (m == 2) { int k = (int)(i & (2 * sz - 1)); return k >= sz ? 2 * sz - 1 - k : k; }
    return (int)(i & (sz - 1));
}
/* floor(f * 2^sh) saturado */
static int64_t to_fx(float f, int sh) {
    if (f != f) return 2147483647;
    double r = floor(ldexp((double)f, sh));
    if (r >= 2147483647.0) return 2147483647;
    if (r <= -2147483648.0) return -2147483648LL;
    return (int64_t)r;
}
static uint32_t lerp4(uint32_t a, uint32_t b, uint32_t f) {
    uint32_t o = 0;
    for (int c = 0; c < 4; c++) {
        uint32_t x = (a >> (8 * c)) & 255, y = (b >> (8 * c)) & 255;
        o |= (((x * (256 - f) + y * f + 128) >> 8) & 255) << (8 * c);
    }
    return o;
}
static void x565(uint32_t c, int *o) {
    int r = (c >> 11) & 31, g = (c >> 5) & 63, b = c & 31;
    o[0] = (r << 3) | (r >> 2); o[1] = (g << 2) | (g >> 4); o[2] = (b << 3) | (b >> 2);
}
static uint32_t bc1(const uint8_t *b, int t, int opaque) {
    uint32_t c0 = b[0] | (b[1] << 8), c1 = b[2] | (b[3] << 8);
    uint32_t ix = b[4] | (b[5] << 8) | (b[6] << 16) | ((uint32_t)b[7] << 24);
    int i = (ix >> (2 * t)) & 3, p[2][3], o[3];
    x565(c0, p[0]); x565(c1, p[1]);
    if (i == 3 && !opaque && c0 <= c1) return 0;
    for (int k = 0; k < 3; k++) {
        int a = p[0][k], d = p[1][k];
        o[k] = i == 0 ? a : i == 1 ? d : (opaque || c0 > c1) ? (i == 2 ? (2 * a + d + 1) / 3 : (a + 2 * d + 1) / 3) : (a + d) / 2;
    }
    return o[0] | (o[1] << 8) | (o[2] << 16) | 0xFF000000u;
}
static uint32_t bc3a(const uint8_t *b, int t) {
    uint64_t ix = 0;
    for (int k = 0; k < 6; k++) ix |= (uint64_t)b[2 + k] << (8 * k);
    int a = b[0], d = b[1], i = (ix >> (3 * t)) & 7;
    if (i == 0) return a;
    if (i == 1) return d;
    if (a > d) return ((8 - i) * a + (i - 1) * d + 3) / 7;
    if (i == 6) return 0;
    if (i == 7) return 255;
    return ((6 - i) * a + (i - 1) * d + 2) / 5;
}
static uint32_t texel(const kr_tex_t *d, int lev, int x, int y, int wl) {
    const uint8_t *b = (const uint8_t *)(uintptr_t)(d->base + d->level_off[lev]);
    int bw = wl > 4 ? wl / 4 : 1, bi = (y / 4) * bw + x / 4, t = (y & 3) * 4 + (x & 3), li = y * wl + x;
    switch ((d->cfg >> 19) & 15) {
    case KR_TEX_RGBA8_TILED: return ((const uint32_t *)b)[bi * 16 + t];
    case KR_TEX_RGB565: { int o[3]; x565(((const uint16_t *)b)[li], o); return o[0] | (o[1] << 8) | (o[2] << 16) | 0xFF000000u; }
    case KR_TEX_L8: return b[li] * 0x010101u | 0xFF000000u;
    case KR_TEX_A8: return ((uint32_t)b[li] << 24) | 0xFFFFFFu;
    case KR_TEX_BC1: return bc1(b + 8 * bi, t, 0);
    case KR_TEX_BC3: return (bc1(b + 16 * bi + 8, t, 1) & 0xFFFFFFu) | (bc3a(b + 16 * bi, t) << 24);
    default: return ((const uint32_t *)b)[li];
    }
}
static uint32_t sample(const kr_tex_t *d, int64_t su, int64_t sv, int lev) {
    int lw = d->cfg & 15, lh = (d->cfg >> 4) & 15, wu = (d->cfg >> 12) & 3, wv = (d->cfg >> 14) & 3;
    int bil = (d->cfg >> 16) & 1;
    int wl = lw > lev ? 1 << (lw - lev) : 1, hl = lh > lev ? 1 << (lh - lev) : 1;
    su >>= lev < lw ? lev : lw; sv >>= lev < lh ? lev : lh;
    uint32_t fx = 0, fy = 0;
    if (bil) { su -= 128; sv -= 128; fx = su & 255; fy = sv & 255; }
    int x0 = wrapc(su >> 8, wl, wu), x1 = wrapc((su >> 8) + 1, wl, wu);
    int y0 = wrapc(sv >> 8, hl, wv), y1 = wrapc((sv >> 8) + 1, hl, wv);
    return lerp4(lerp4(texel(d, lev, x0, y0, wl), texel(d, lev, x1, y0, wl), fx),
                 lerp4(texel(d, lev, x0, y1, wl), texel(d, lev, x1, y1, wl), fx), fy);
}
/* u,v dos 4 pixels do quad: a lane amostrada define a posição; 0, 1 e 2, o LOD */
uint32_t host_tex_quad(const float *u, const float *v, const void *desc, int lane) {
    const kr_tex_t *d = (const kr_tex_t *)desc;
    int lw = d->cfg & 15, lh = (d->cfg >> 4) & 15, lmax = (d->cfg >> 8) & 15, mip = (d->cfg >> 17) & 3;
    int64_t su[4], sv[4];
    for (int k = 0; k < 4; k++) { su[k] = to_fx(u[k], lw + 8); sv[k] = to_fx(v[k], lh + 8); }
    int lod = 0;
    if (mip) {
        int64_t r = 0, dd[4] = {su[1] - su[0], sv[1] - sv[0], su[2] - su[0], sv[2] - sv[0]};
        for (int k = 0; k < 4; k++) { if (dd[k] < 0) dd[k] = -dd[k]; if (dd[k] > r) r = dd[k]; }
        if (r >= 256) {
            int e = 0;
            while ((r >> e) >= 512) e++;
            lod = e * 256 + (int)((r >> e) & 255);
            if (lod > lmax * 256) lod = lmax * 256;
        }
    }
    if (mip == 1) { int l = (lod + 128) >> 8; return sample(d, su[lane], sv[lane], l > lmax ? lmax : l); }
    if (mip == 2) {
        uint32_t c = sample(d, su[lane], sv[lane], lod >> 8);
        if ((lod & 255) && (lod >> 8) < lmax) c = lerp4(c, sample(d, su[lane], sv[lane], (lod >> 8) + 1), lod & 255);
        return c;
    }
    return sample(d, su[lane], sv[lane], 0);
}

/* O shader roda uma vez por pixel do quad só para capturar as coordenadas de textura
 * (derivadas) e depois para valer. */
#define MAXTEX 8
static int   q_mode = -1, q_n, q_lane;
static float q_u[MAXTEX][4], q_v[MAXTEX][4];
uint32_t kr_tex(float u, float v, const void *desc) {
    int n = q_n++;
    if (q_mode >= 0) { q_u[n][q_mode] = u; q_v[n][q_mode] = v; return 0xFFFFFFFFu; }
    return host_tex_quad(q_u[n], q_v[n], desc, q_lane);
}
int host_fs_shade(uint32_t tri, const float *l1, const float *l2, int lane, uint32_t *out) {
    const kr_tri_t *t = (const kr_tri_t *)(uintptr_t)tri;
    if (((const kr_draw_t *)(uintptr_t)t->user[0])->tex)
        for (int p = 0; p < 4; p++) { q_mode = p; q_n = 0; kr_fs_shade(t, l1[p], l2[p], out); }
    q_mode = -1; q_n = 0; q_lane = lane;
    return kr_fs_shade(t, l1[lane], l2[lane], out);
}
