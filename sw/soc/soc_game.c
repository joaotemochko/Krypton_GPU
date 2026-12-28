/*
 * Quadros 3D no Alchemist RV SoC: a CPU (Nebula ou Supernova) anima a cena e monta as
 * matrizes; a GPU Krypton faz vértices, recorte, rasterização, textura e ROP.
 * No fim deixa em KR_CHECK_VA a descrição do último quadro para o verificador do testbench
 * (Vkrypton_gpu memcheck), que o refaz com o modelo de referência exato.
 */
#include "krypton_gfx.h"
#ifndef KR_CPU_NAME
#define KR_CPU_NAME "CPU"
#endif
#ifndef W
#define W 160
#endif
#ifndef H
#define H 120
#endif
#ifndef FRAMES
#define FRAMES 4
#endif
#define KR_CHECK_VA 0x01F00000u

static volatile uint8_t *const UART = (volatile uint8_t *)0x10000000UL;
static void puts_(const char *s) { while (*s) *UART = (uint8_t)*s++; }
static void putu(uint64_t v) { char b[24]; int n = 0; do { b[n++] = '0' + v % 10; v /= 10; } while (v); while (n) *UART = b[--n]; }
static uint64_t rdcycle(void) { uint64_t c; __asm__ volatile("rdcycle %0" : "=r"(c)); return c; }
void soc_exit(int code) { *(volatile uint32_t *)0x100000UL = code ? (0x3333u | ((uint32_t)code << 16)) : 0x5555u; for (;;) ; }
static void gpu_erro(void) {
    static const uint32_t r[] = {KR_REG_STATUS, KR_REG_ERR_PC, KR_REG_ERR_INSTR, KR_REG_ERR_WHERE};
    puts_("[CPU] erro da GPU (status, pc, instrução, onde):");
    for (int i = 0; i < 4; i++) { puts_(" "); putu(kr_rd(r[i])); }
    puts_("\r\n");
    soc_exit(3);
}
void soc_trap(uint64_t cause, uint64_t epc, uint64_t tval) {
    puts_("\r\n[CPU] TRAP mcause="); putu(cause); puts_(" mepc="); putu(epc); puts_(" mtval="); putu(tval); puts_("\r\n");
    soc_exit(9);
}
#pragma GCC optimize("no-tree-loop-distribute-patterns")
void *memset(void *d, int c, unsigned long n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }
void *memcpy(void *d, const void *s, unsigned long n) { unsigned char *p = d; const unsigned char *q = s; while (n--) *p++ = *q++; return d; }

/* ---- matemática ---- */
typedef struct { float m[16]; } mat4;
static float sin_(float x) {
    const float tau = 6.2831853f;
    x -= tau * (float)(int)(x / tau);
    if (x > 3.1415927f) x -= tau; else if (x < -3.1415927f) x += tau;
    if (x > 1.5707963f) x = 3.1415927f - x; else if (x < -1.5707963f) x = -3.1415927f - x;
    float x2 = x * x;
    return x * (1 + x2 * (-1.6666667e-1f + x2 * (8.3333333e-3f + x2 * (-1.9841270e-4f + x2 * 2.7557319e-6f))));
}
static float cos_(float x) { return sin_(x + 1.5707963f); }
static mat4 ident(void) { mat4 r = {{0}}; r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1; return r; }
static mat4 mul(mat4 a, mat4 b) {
    mat4 r;
    for (int c = 0; c < 4; c++) for (int i = 0; i < 4; i++)
        r.m[c * 4 + i] = a.m[i] * b.m[c * 4] + a.m[4 + i] * b.m[c * 4 + 1] + a.m[8 + i] * b.m[c * 4 + 2] + a.m[12 + i] * b.m[c * 4 + 3];
    return r;
}
static mat4 trans(float x, float y, float z) { mat4 r = ident(); r.m[12] = x; r.m[13] = y; r.m[14] = z; return r; }
static mat4 roty(float a) { mat4 r = ident(); r.m[0] = r.m[10] = cos_(a); r.m[8] = sin_(a); r.m[2] = -r.m[8]; return r; }
static mat4 rotx(float a) { mat4 r = ident(); r.m[5] = r.m[10] = cos_(a); r.m[6] = sin_(a); r.m[9] = -r.m[6]; return r; }
static mat4 persp(float cot, float aspect, float n, float f) {
    mat4 r = {{0}};
    r.m[0] = cot / aspect; r.m[5] = cot; r.m[10] = f / (n - f); r.m[11] = -1; r.m[14] = n * f / (n - f);
    return r;
}

/* ---- malhas e texturas (memória da GPU, não-cacheável) ---- */
static uint32_t rgba(int r, int g, int b, int a) { return (uint32_t)(r | (g << 8) | (b << 16)) | ((uint32_t)a << 24); }
static void vtx(volatile kr_vtx_t *p, float x, float y, float z, float u, float v, uint32_t c) {
    p->x = x; p->y = y; p->z = z; p->u = u; p->v = v; p->rgba = c;
}
static krg_mesh_t mesh_new(krg_t *g, uint32_t nv, uint32_t nt) {
    krg_mesh_t m = {krg_alloc(g, nv * sizeof(kr_vtx_t)), krg_alloc(g, nt * 12), nv, nt};
    if (!m.vin || !m.idx) { puts_("[CPU] sem memória\r\n"); soc_exit(4); }
    return m;
}
static krg_mesh_t make_terrain(krg_t *g, int n, float half) {
    krg_mesh_t m = mesh_new(g, (n + 1) * (n + 1), 2 * n * n);
    volatile kr_vtx_t *v = kr_ptr(m.vin); volatile uint32_t *ix = kr_ptr(m.idx);
    for (int j = 0; j <= n; j++) for (int i = 0; i <= n; i++) {
        float x = -half + 2 * half * i / n, z = -half + 2 * half * j / n, y = 0.5f * sin_(x * 0.5f) * cos_(z * 0.4f);
        int l = 190 + (int)(100 * y);
        vtx(v++, x, y, z, x * 0.5f, z * 0.5f, rgba(l, l, l, 255));
    }
    for (int j = 0; j < n; j++) for (int i = 0; i < n; i++) {
        uint32_t a = j * (n + 1) + i, q[6] = {a, a + n + 1, a + n + 2, a, a + n + 2, a + 1};
        for (int k = 0; k < 6; k++) *ix++ = q[k];
    }
    return m;
}
static krg_mesh_t make_cube(krg_t *g) {
    static const signed char p[8][3] = {{-1,-1,-1},{1,-1,-1},{1,1,-1},{-1,1,-1},{-1,-1,1},{1,-1,1},{1,1,1},{-1,1,1}};
    static const unsigned char f[6][4] = {{4,5,6,7},{1,0,3,2},{5,1,2,6},{0,4,7,3},{7,6,2,3},{0,1,5,4}};
    static const unsigned char l[6] = {230, 150, 190, 170, 255, 90};
    krg_mesh_t m = mesh_new(g, 24, 12);
    volatile kr_vtx_t *v = kr_ptr(m.vin); volatile uint32_t *ix = kr_ptr(m.idx);
    for (uint32_t k = 0; k < 6; k++) {
        for (int i = 0; i < 4; i++) {
            const signed char *q = p[f[k][i]];
            vtx(v++, q[0], q[1], q[2], i == 1 || i == 2, i < 2, rgba(l[k], l[k], l[k], 255));
        }
        uint32_t q[6] = {0, 1, 2, 0, 2, 3};
        for (int i = 0; i < 6; i++) *ix++ = 4 * k + q[i];
    }
    return m;
}
static krg_mesh_t make_quad(krg_t *g, uint32_t c) {
    krg_mesh_t m = mesh_new(g, 4, 2);
    volatile kr_vtx_t *v = kr_ptr(m.vin); volatile uint32_t *ix = kr_ptr(m.idx);
    vtx(v, -1, -1, 0, 0, 1, c); vtx(v + 1, 1, -1, 0, 1, 1, c); vtx(v + 2, 1, 1, 0, 1, 0, c); vtx(v + 3, -1, 1, 0, 0, 0, c);
    uint32_t q[6] = {0, 1, 2, 0, 2, 3};
    for (int i = 0; i < 6; i++) ix[i] = q[i];
    return m;
}
/* RGB565 32x32 com mipmaps trilineares */
static uint32_t make_tex(krg_t *g, int kind) {
    uint32_t desc = krg_alloc(g, 64), base = krg_alloc(g, 2 * 1366), off = 0;
    volatile kr_tex_t *d = kr_ptr(desc);
    if (!desc || !base) { puts_("[CPU] sem memória\r\n"); soc_exit(4); }
    d->base = base; d->cfg = KR_TEX_CFG(5, 5, 6, KR_WRAP_REPEAT, KR_WRAP_REPEAT, 1, KR_MIP_LINEAR) | KR_TEX_FMT(KR_TEX_RGB565);
    for (int l = 0; l < 6; l++) {
        int n = 32 >> l;
        volatile uint16_t *t = kr_ptr(base + off);
        d->level_off[l] = off;
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) {
            int X = x << l, Y = y << l, r, gg, b;
            if (kind) { int e = X < 3 || Y < 3 || X > 28 || Y > 28 || (X - Y < 2 && Y - X < 2); r = e ? 14 : 24; gg = e ? 20 : 36; b = e ? 4 : 10; }
            else { int e = ((X * 7 + Y * 13) ^ (X * Y)) & 15; r = 6 + e / 4; gg = 26 + e; b = 5 + e / 5; }
            t[y * n + x] = (uint16_t)(r << 11 | gg << 5 | b);
        }
        off += 2 * n * n;
    }
    return desc;
}

int main(void) {
    static kr_dev_t dev; static krg_t g;
    puts_("\r\n[CPU] Alchemist RV SoC: " KR_CPU_NAME " RV64 + GPU Krypton, demonstração 3D\r\n");
    if (kr_init(&dev, 0x00100000, 4096, 0x00180000)) { puts_("[CPU] GPU não encontrada\r\n"); soc_exit(2); }
    krg_cfg_t cfg = {W, H, rgba(110, 160, 220, 255), 1024, 1024, 0x01000000, 0x01100000, 0x01200000, 0x02000000, 0x03F00000};
    if (krg_init(&g, &dev, &cfg)) { puts_("[CPU] heap da GPU insuficiente\r\n"); soc_exit(4); }

    const uint32_t zopq = KR_ROP_ZFUNC(KR_Z_LESS) | KR_ROP_ZTEST | KR_ROP_ZWRITE;
    const uint32_t zblend = KR_ROP_ZFUNC(KR_Z_LESS) | KR_ROP_ZTEST | KR_ROP_BLEND | KR_ROP_SRC(KR_BF_SRC_ALPHA) | KR_ROP_DST(KR_BF_INV_SRC_ALPHA);
    krg_mesh_t terrain = make_terrain(&g, 12, 12), cube = make_cube(&g), glass = make_quad(&g, rgba(90, 200, 255, 120));
    krg_state_t s_ground = {zopq, KR_CULL_BACK, make_tex(&g, 0), 0}, s_crate = {zopq, KR_CULL_BACK, make_tex(&g, 1), 0},
                s_glass = {zblend, KR_CULL_NONE, 0, 0};
    mat4 proj = persp(1.6f, (float)W / H, 0.1f, 60.0f);

    uint32_t seq = 0;
    uint64_t t0 = rdcycle(), cpu = 0;
    for (int fr = 0; fr < FRAMES; fr++) {
        if (krg_begin(&g)) gpu_erro();
        uint64_t a = rdcycle();
        float t = 0.3f * fr;
        mat4 vp = mul(proj, mul(rotx(0.2f), mul(roty(0.15f * t), trans(0, -1.7f, -6.0f + t))));
        krg_draw(&g, &terrain, &s_ground, vp.m);
        for (int k = 0; k < 6; k++) {
            mat4 m = mul(trans(-3.5f + 1.5f * k, 0.9f + 0.4f * sin_(t + k), -1.5f * (k % 3)), mul(roty(t + k), rotx(0.5f * t)));
            for (int i = 0; i < 12; i++) m.m[i] *= 0.6f;
            krg_draw(&g, &cube, &s_crate, mul(vp, m).m);
        }
        krg_draw(&g, &glass, &s_glass, mul(vp, trans(0.4f, 1.2f, 2.0f)).m);
        seq = krg_end(&g);
        cpu += rdcycle() - a;
    }
    if (kr_wait(&dev, seq)) gpu_erro();
    uint64_t t1 = rdcycle();

    krg_frame_t *last = &g.f[(FRAMES - 1) % KRG_FRAMES];
    volatile uint32_t *chk = kr_ptr(KR_CHECK_VA);
    chk[0] = 0x4B434845; chk[1] = last->rt; chk[2] = last->tris; chk[3] = g.ntri; chk[4] = last->draws; chk[5] = g.ndraw; chk[6] = last->ovf_ctr;
    puts_("[CPU] "); putu(FRAMES); puts_(" quadros "); putu(W); puts_("x"); putu(H); puts_(", "); putu(g.ntri);
    puts_(" triângulos/quadro: "); putu((t1 - t0) / FRAMES); puts_(" ciclos/quadro, dos quais "); putu(cpu / FRAMES);
    puts_(" da CPU montando comandos; draws recusados: "); putu(g.dropped); puts_("\r\n");
    return g.dropped ? 1 : 0;
}
