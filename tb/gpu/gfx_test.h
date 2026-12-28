// Teste gráfico: cena 3D renderizada pela GPU e por um modelo de referência exato.
#pragma once
#include "gpu_sim.h"
#include "kr_gfx.h"
#include <cmath>
#include <sys/mman.h>
#include <vector>

extern "C" {
void host_run_vs(uint32_t args, uint32_t n);
void host_run_setup(uint32_t args, uint32_t n);
int  host_fs_shade(uint32_t tri, const float *l1, const float *l2, int lane, uint32_t *out);
uint32_t host_tex_quad(const float *u, const float *v, const void *desc, int lane);
}

// espelho do espaço virtual da GPU no processo (mesmos endereços)
static const uint32_t MIR_LO = 0x01000000, MIR_HI = 0x0E000000;
static bool mirror_init() {
    void *p = mmap((void *)(uintptr_t)MIR_LO, MIR_HI - MIR_LO, PROT_READ | PROT_WRITE,
                   MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE | MAP_NORESERVE, -1, 0);
    if (p != (void *)(uintptr_t)MIR_LO) { fprintf(stderr, "não foi possível espelhar a memória da GPU\n"); return false; }
    return true;
}
static inline void *mir(uint32_t va) { return (void *)(uintptr_t)va; }

// escreve na memória da GPU e no espelho
static void put(GpuSim &s, uint32_t va, const void *p, size_t n) { s.write(va, p, n); memcpy(mir(va), p, n); }

// ------------------------------------------------------------------ matrizes (coluna-maior)
struct M4 { float m[16]; };
static M4 mul(const M4 &a, const M4 &b) {
    M4 r{};
    for (int c = 0; c < 4; c++)
        for (int rr = 0; rr < 4; rr++) {
            float s = 0;
            for (int k = 0; k < 4; k++) s += a.m[k * 4 + rr] * b.m[c * 4 + k];
            r.m[c * 4 + rr] = s;
        }
    return r;
}
static M4 ident() { M4 r{}; r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1; return r; }
static M4 persp(float fovy, float aspect, float zn, float zf) {
    M4 r{};
    float f = 1.0f / tanf(fovy / 2);
    r.m[0] = f / aspect; r.m[5] = f;
    r.m[10] = zf / (zn - zf); r.m[11] = -1;
    r.m[14] = zn * zf / (zn - zf);
    return r;
}
static M4 translate(float x, float y, float z) { M4 r = ident(); r.m[12] = x; r.m[13] = y; r.m[14] = z; return r; }
static M4 rot_y(float a) { M4 r = ident(); r.m[0] = cosf(a); r.m[8] = sinf(a); r.m[2] = -sinf(a); r.m[10] = cosf(a); return r; }
static M4 rot_x(float a) { M4 r = ident(); r.m[5] = cosf(a); r.m[9] = -sinf(a); r.m[6] = sinf(a); r.m[10] = cosf(a); return r; }

// ------------------------------------------------------------------ cena
struct Mesh { std::vector<kr_vtx_t> v; std::vector<uint32_t> i; };

static void quad(Mesh &m, kr_vtx_t a, kr_vtx_t b, kr_vtx_t c, kr_vtx_t d) {
    uint32_t base = m.v.size();
    m.v.push_back(a); m.v.push_back(b); m.v.push_back(c); m.v.push_back(d);
    uint32_t ix[6] = {0, 1, 2, 0, 2, 3};
    for (uint32_t k : ix) m.i.push_back(base + k);
}
static uint32_t rgba(int r, int g, int b, int a) { return r | (g << 8) | (b << 16) | ((uint32_t)a << 24); }

static Mesh make_ground() {
    Mesh m;
    float s = 20, t = 10;
    quad(m, {-s, 0, s, 0, 0, rgba(255, 255, 255, 255)}, {s, 0, s, t, 0, rgba(255, 255, 255, 255)},
            {s, 0, -s, t, t, rgba(180, 180, 255, 255)}, {-s, 0, -s, 0, t, rgba(180, 180, 255, 255)});
    return m;
}
static Mesh make_cube() {
    Mesh m;
    const float p[8][3] = {{-1,-1,-1},{1,-1,-1},{1,1,-1},{-1,1,-1},{-1,-1,1},{1,-1,1},{1,1,1},{-1,1,1}};
    const int f[6][4] = {{4,5,6,7},{1,0,3,2},{5,1,2,6},{0,4,7,3},{7,6,2,3},{0,1,5,4}};
    const uint32_t col[6] = {rgba(255,80,80,255), rgba(80,255,80,255), rgba(80,80,255,255),
                             rgba(255,255,80,255), rgba(80,255,255,255), rgba(255,80,255,255)};
    for (int k = 0; k < 6; k++) {
        auto V = [&](int i, float u, float v) { return kr_vtx_t{p[f[k][i]][0], p[f[k][i]][1], p[f[k][i]][2], u, v, col[k]}; };
        quad(m, V(0, 0, 1), V(1, 1, 1), V(2, 1, 0), V(3, 0, 0));
    }
    return m;
}
static Mesh make_billboard(float cx, float cy, float cz, float h, uint32_t c) {
    Mesh m;
    quad(m, {cx - h, cy - h, cz, 0, 1, c}, {cx + h, cy - h, cz, 1, 1, c},
            {cx + h, cy + h, cz, 1, 0, c}, {cx - h, cy + h, cz, 0, 0, c});
    return m;
}

typedef std::vector<uint32_t> Img;
static int tex_bytes(int fmt, int w, int h) {
    int b = std::max(1, w / 4) * std::max(1, h / 4);
    switch (fmt) {
    case KR_TEX_RGBA8_TILED: return b * 64;
    case KR_TEX_RGB565: return w * h * 2;
    case KR_TEX_L8: case KR_TEX_A8: return w * h;
    case KR_TEX_BC1: return b * 8;
    case KR_TEX_BC3: return b * 16;
    default: return w * h * 4;
    }
}
static uint16_t to565(uint32_t c) { return ((c & 0xF8) << 8) | ((c >> 5) & 0x7E0) | ((c >> 19) & 31); }
// compressor simples: extremos = texels de menor e maior luminância do bloco
static void enc_bc1(const uint32_t *t, uint8_t *o) {
    auto lum = [](uint32_t c) { return 2 * (int)(c & 255) + 5 * (int)((c >> 8) & 255) + (int)((c >> 16) & 255); };
    uint32_t lo = t[0], hi = t[0];
    for (int i = 1; i < 16; i++) { if (lum(t[i]) < lum(lo)) lo = t[i]; if (lum(t[i]) > lum(hi)) hi = t[i]; }
    uint16_t c0 = to565(hi), c1 = to565(lo);
    if (c0 < c1) { std::swap(c0, c1); std::swap(hi, lo); }
    uint32_t ix = 0;
    if (c0 != c1)
        for (int i = 0; i < 16; i++) {
            int best = 1 << 30, bi = 0;
            for (int k = 0; k < 4; k++) {
                int e = 0;
                for (int c = 0; c < 24; c += 8) {
                    int a = (hi >> c) & 255, b = (lo >> c) & 255, p = k == 0 ? a : k == 1 ? b : k == 2 ? (2 * a + b) / 3 : (a + 2 * b) / 3;
                    int d = p - (int)((t[i] >> c) & 255); e += d * d;
                }
                if (e < best) { best = e; bi = k; }
            }
            ix |= (uint32_t)bi << (2 * i);
        }
    memcpy(o, &c0, 2); memcpy(o + 2, &c1, 2); memcpy(o + 4, &ix, 4);
}
static void enc_a(const uint32_t *t, uint8_t *o) {
    int lo = 255, hi = 0;
    for (int i = 0; i < 16; i++) { int a = t[i] >> 24; lo = std::min(lo, a); hi = std::max(hi, a); }
    uint64_t ix = 0;
    if (hi > lo)
        for (int i = 0; i < 16; i++) {
            int a = t[i] >> 24, k = ((hi - a) * 7 + (hi - lo) / 2) / (hi - lo);          // 0 = hi .. 7 = lo
            ix |= (uint64_t)(k == 0 ? 0 : k == 7 ? 1 : k + 1) << (3 * i);
        }
    o[0] = hi; o[1] = lo;
    for (int k = 0; k < 6; k++) o[2 + k] = ix >> (8 * k);
}
static std::vector<uint8_t> tex_encode(int fmt, const Img &px, int w, int h) {
    std::vector<uint8_t> o(tex_bytes(fmt, w, h));
    int bw = std::max(1, w / 4), bh = std::max(1, h / 4);
    if (fmt == KR_TEX_RGBA8_TILED || fmt >= KR_TEX_BC1) {
        for (int by = 0; by < bh; by++)
            for (int bx = 0; bx < bw; bx++) {
                uint32_t t[16];
                for (int i = 0; i < 16; i++) t[i] = px[std::min(h - 1, by * 4 + i / 4) * w + std::min(w - 1, bx * 4 + i % 4)];
                int b = by * bw + bx;
                if (fmt == KR_TEX_RGBA8_TILED) memcpy(&o[b * 64], t, 64);
                else if (fmt == KR_TEX_BC1) enc_bc1(t, &o[b * 8]);
                else { enc_a(t, &o[b * 16]); enc_bc1(t, &o[b * 16 + 8]); }
            }
    } else
        for (int i = 0; i < w * h; i++) {
            if (fmt == KR_TEX_RGBA8) memcpy(&o[i * 4], &px[i], 4);
            else if (fmt == KR_TEX_RGB565) { uint16_t c = to565(px[i]); memcpy(&o[i * 2], &c, 2); }
            else o[i] = fmt == KR_TEX_A8 ? px[i] >> 24 : (px[i] >> 8) & 255;
        }
    return o;
}
struct Tex { uint32_t desc; };
static Tex make_texture(GpuSim &s, int lw, int lh, uint32_t (*gen)(int, int), uint32_t wrap, int fmt = KR_TEX_RGBA8,
                        int mip = KR_MIP_NONE, int bil = 1) {
    int nlev = mip ? std::max(lw, lh) + 1 : 1;
    std::vector<uint8_t> all;
    kr_tex_t d{};
    Img px((1 << lw) * (1 << lh));
    int w = 1 << lw, h = 1 << lh;
    for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) px[y * w + x] = gen(x, y);
    for (int l = 0; l < nlev; l++) {
        auto e = tex_encode(fmt, px, w, h);
        d.level_off[l] = all.size();
        all.insert(all.end(), e.begin(), e.end());
        int nw = std::max(1, w / 2), nh = std::max(1, h / 2);
        Img n(nw * nh);
        for (int y = 0; y < nh; y++) for (int x = 0; x < nw; x++) {
            uint32_t o = 0;
            for (int c = 0; c < 32; c += 8) {
                int v = 0;
                for (int k = 0; k < 4; k++) v += (px[std::min(h - 1, 2 * y + k / 2) * w + std::min(w - 1, 2 * x + k % 2)] >> c) & 255;
                o |= (uint32_t)((v + 2) / 4) << c;
            }
            n[y * nw + x] = o;
        }
        px = n; w = nw; h = nh;
    }
    d.base = s.alloc(all.size(), 64);
    put(s, d.base, all.data(), all.size());
    d.cfg = KR_TEX_CFG(lw, lh, nlev, wrap, wrap, bil, mip) | KR_TEX_FMT(fmt);
    uint32_t dva = s.alloc(64, 64);
    put(s, dva, &d, 64);
    return {dva};
}
static uint32_t gen_checker(int x, int y) {
    return ((x / 8 + y / 8) & 1) ? rgba(240, 240, 240, 255) : rgba(60, 90, 60, 255);
}
static uint32_t gen_bricks(int x, int y) {
    int row = y / 8, off = (row & 1) ? 8 : 0;
    bool mortar = (y % 8 == 0) || ((x + off) % 16 == 0);
    int n = (x * 37 + y * 91) % 23;
    return mortar ? rgba(200, 200, 190, 255) : rgba(150 + n, 60 + n, 40, 255);
}
static uint32_t gen_holes(int x, int y) {
    int dx = (x % 16) - 8, dy = (y % 16) - 8;
    bool hole = dx * dx + dy * dy < 20;
    return hole ? rgba(255, 255, 255, 0) : rgba(255, 220, 120, 255);
}

// ------------------------------------------------------------------ referência
static bool zcmp(int f, float z, float d) {
    switch (f) {
    case 0: return false; case 1: return z < d; case 2: return z == d; case 3: return z <= d;
    case 4: return z > d; case 5: return z != d; case 6: return z >= d; default: return true;
    }
}
static uint8_t mul8(uint32_t a, uint32_t b) { uint32_t p = a * b + 128; return (p + (p >> 8)) >> 8; }
static uint32_t bfac(int f, uint32_t s, uint32_t d, int c) {
    switch (f) {
    case 0: return 0; case 1: return 255;
    case 2: return (s >> (8 * c)) & 255; case 3: return 255 - ((s >> (8 * c)) & 255);
    case 4: return s >> 24; case 5: return 255 - (s >> 24);
    case 6: return (d >> (8 * c)) & 255; case 7: return 255 - ((d >> (8 * c)) & 255);
    case 8: return d >> 24; default: return 255 - (d >> 24);
    }
}
static uint32_t blend(uint32_t st, uint32_t s, uint32_t d) {
    if (!(st & KR_ROP_BLEND)) return s;
    uint32_t o = 0;
    for (int c = 0; c < 4; c++) {
        uint32_t v = mul8((s >> (8 * c)) & 255, bfac((st >> 6) & 15, s, d, c)) +
                     mul8((d >> (8 * c)) & 255, bfac((st >> 10) & 15, s, d, c));
        o |= (v > 255 ? 255u : v) << (8 * c);
    }
    return o;
}

static void ref_render(uint32_t tri_base, uint32_t nslots, const kr_rt_t &rt,
                       std::vector<uint32_t> &col, std::vector<float> &dep) {
    int W = rt.width, H = rt.height;
    col.assign(W * H, rt.clear_color);
    dep.assign(W * H, rt.clear_depth);
    std::vector<uint32_t> order;
    for (uint32_t s = 0; s < nslots; s++) {
        const kr_tri_t *t = (const kr_tri_t *)mir(tri_base + 64 * s);
        order.push_back(s);
        for (int k = 0; k < (int)KR_TRI_NCHAIN(t->state); k++) order.push_back(t->user[1] + k);
    }
    for (uint32_t s : order) {
        const kr_tri_t *t = (const kr_tri_t *)mir(tri_base + 64 * s);
        if (t->state & KR_TRI_CULLED) continue;
        int64_t vx[3] = {t->x0, t->x1, t->x2}, vy[3] = {t->y0, t->y1, t->y2};
        int64_t area = (vx[1] - vx[0]) * (vy[2] - vy[0]) - (vy[1] - vy[0]) * (vx[2] - vx[0]);
        if (area == 0) continue;
        bool neg = area < 0;
        int64_t A[3], B[3]; int bias[3];
        for (int e = 0; e < 3; e++) {
            int a = (e + 1) % 3, b = (e + 2) % 3;
            A[e] = vy[a] - vy[b]; B[e] = vx[b] - vx[a];
            int64_t an = neg ? -A[e] : A[e], bn = neg ? -B[e] : B[e];
            bias[e] = !((an > 0) || (an == 0 && bn > 0));
        }
        int64_t mnx = std::min({vx[0], vx[1], vx[2]}) >> 8, mxx = std::max({vx[0], vx[1], vx[2]}) >> 8;
        int64_t mny = std::min({vy[0], vy[1], vy[2]}) >> 8, mxy = std::max({vy[0], vy[1], vy[2]}) >> 8;
        mnx = std::max<int64_t>(mnx, 0); mny = std::max<int64_t>(mny, 0);
        mxx = std::min<int64_t>(mxx, W - 1); mxy = std::min<int64_t>(mxy, H - 1);
        float dz1 = t->z1 - t->z0, dz2 = t->z2 - t->z0;
        uint32_t st = t->state & 0xFFFF;
        for (int64_t py = mny; py <= mxy; py++)
            for (int64_t px = mnx; px <= mxx; px++) {
                int64_t cx = px * 256 + 128, cy = py * 256 + 128, E[3];
                bool in = true;
                for (int e = 0; e < 3; e++) {
                    int a = (e + 1) % 3;
                    E[e] = A[e] * (cx - vx[a]) + B[e] * (cy - vy[a]);
                    if ((neg ? -E[e] : E[e]) < bias[e]) in = false;
                }
                if (!in) continue;
                float q1[4], q2[4];
                int lane = (py & 1) * 2 + (px & 1);
                for (int q = 0; q < 4; q++) {
                    int64_t ox = ((q & 1) - (px & 1)) * 256, oy = ((q >> 1) - (py & 1)) * 256;
                    int64_t e1 = E[1] + A[1] * ox + B[1] * oy, e2 = E[2] + A[2] * ox + B[2] * oy;
                    q1[q] = (float)(neg ? -e1 : e1) * fabsf(t->inv_area); q2[q] = (float)(neg ? -e2 : e2) * fabsf(t->inv_area);
                }
                float l1 = q1[lane], l2 = q2[lane];
                float z = fmaf(l2, dz2, fmaf(l1, dz1, t->z0));
                if (std::isnan(z) || std::signbit(z)) z = 0; else if (z > 1) z = 1;
                float &d = dep[py * W + px];
                if ((st & KR_ROP_ZTEST) && !(st & KR_ROP_LATEZ)) {
                    if (!zcmp(st & 7, z, d)) continue;
                    if (st & KR_ROP_ZWRITE) d = z;
                }
                uint32_t c;
                if (!host_fs_shade(tri_base + 64 * s, q1, q2, lane, &c)) continue;
                if ((st & KR_ROP_ZTEST) && (st & KR_ROP_LATEZ)) {
                    if (!zcmp(st & 7, z, d)) continue;
                    if (st & KR_ROP_ZWRITE) d = z;
                }
                if (!(st & KR_ROP_NOCOLOR)) col[py * W + px] = blend(st, c, col[py * W + px]);
            }
    }
}

static void write_ppm(const char *path, const std::vector<uint32_t> &c, int W, int H) {
    FILE *f = fopen(path, "wb");
    if (!f) return;
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (int i = 0; i < W * H; i++) { uint8_t p[3] = {(uint8_t)c[i], (uint8_t)(c[i] >> 8), (uint8_t)(c[i] >> 16)}; fwrite(p, 3, 1, f); }
    fclose(f);
}

// ------------------------------------------------------------------ teste
struct DrawObj { Mesh mesh; M4 mvp; uint32_t rop; uint32_t cull; uint32_t tex; uint32_t alpha_test; };

typedef std::vector<DrawObj> Scene;
static const uint32_t ZOPQ = KR_ROP_ZFUNC(KR_Z_LESS) | KR_ROP_ZTEST | KR_ROP_ZWRITE;
static const uint32_t ZBLEND = KR_ROP_ZFUNC(KR_Z_LESS) | KR_ROP_ZTEST | KR_ROP_BLEND | KR_ROP_SRC(KR_BF_SRC_ALPHA) |
                               KR_ROP_DST(KR_BF_INV_SRC_ALPHA);

// cena básica: chão, cubo, alpha test com late-Z e blending
static void scene_basic(GpuSim &s, int fr, int W, int H, Scene &o) {
    if (o.empty()) {
        Tex checker = make_texture(s, 6, 6, gen_checker, KR_WRAP_REPEAT);
        Tex bricks  = make_texture(s, 5, 5, gen_bricks, KR_WRAP_REPEAT);
        Tex holes   = make_texture(s, 5, 5, gen_holes, KR_WRAP_REPEAT);
        o.push_back({make_ground(), ident(), ZOPQ, KR_CULL_NONE, checker.desc, 0});
        o.push_back({make_cube(), ident(), ZOPQ, KR_CULL_BACK, bricks.desc, 0});
        o.push_back({make_billboard(2.6f, 1.2f, 0.5f, 1.1f, rgba(255, 255, 255, 255)), ident(),
                     ZOPQ | KR_ROP_LATEZ, KR_CULL_NONE, holes.desc, 1});
        o.push_back({make_billboard(-0.6f, 0.9f, 1.6f, 1.0f, rgba(80, 160, 255, 140)), ident(), ZBLEND, KR_CULL_NONE, 0, 0});
    }
    float ang = 0.6f + 0.35f * fr;
    M4 vp = mul(persp(1.0f, (float)W / H, 0.5f, 60.0f), mul(rot_x(0.35f), translate(0, -2.2f, -7.5f)));
    for (auto &x : o) x.mvp = vp;
    o[1].mvp = mul(vp, mul(translate(0, 1.3f, 0), mul(rot_y(ang), rot_x(0.4f * ang))));
}

static uint32_t noise(int x, int y) { uint32_t h = x * 374761393u + y * 668265263u; h = (h ^ (h >> 13)) * 1274126177u; return h ^ (h >> 16); }
static uint32_t gen_grass(int x, int y) { int n = noise(x, y) % 60 + noise(x / 8, y / 8) % 40; return rgba(40 + n / 2, 90 + n, 30 + n / 3, 255); }
static uint32_t gen_crate(int x, int y) {
    bool e = (x % 64) < 5 || (y % 64) < 5 || (x % 64) > 58 || (y % 64) > 58 || abs((x % 64) - (y % 64)) < 4;
    int n = noise(x / 2, y) % 30;
    return e ? rgba(110 + n, 70 + n, 30, 255) : rgba(170 + n, 120 + n, 60 + n, 255);
}
static uint32_t gen_smoke(int x, int y) {
    float d = hypotf(x - 31.5f, y - 31.5f) / 32;
    int a = d < 1 ? (int)((1 - d) * 200) : 0;
    return rgba(200 + noise(x, y) % 40, 190, 180, a);
}
static uint32_t gen_leaf(int x, int y) {
    bool in = ((x * 5 + noise(x / 4, y / 4) % 9) % 32 < 18) && ((y * 3 + noise(y / 4, x / 4) % 7) % 32 < 20);
    return in ? rgba(50, 130 + noise(x, y) % 60, 40, 255) : rgba(60, 120, 40, 0);
}
static float height(float x, float z) { return 0.6f * sinf(x * 0.35f) * cosf(z * 0.3f) + 0.25f * sinf(x * 1.1f + z * 0.7f); }
static Mesh make_terrain(int n, float half) {
    Mesh m;
    for (int j = 0; j <= n; j++) for (int i = 0; i <= n; i++) {
        float x = -half + 2 * half * i / n, z = -half + 2 * half * j / n, y = height(x, z);
        int l = std::min(255, std::max(90, (int)(190 + 90 * y)));
        m.v.push_back({x, y, z, x * 0.5f, z * 0.5f, rgba(l, l, l, 255)});
    }
    for (int j = 0; j < n; j++) for (int i = 0; i < n; i++) {
        uint32_t a = j * (n + 1) + i;
        for (uint32_t k : {a, a + n + 1, a + n + 2, a, a + n + 2, a + 1}) m.i.push_back(k);
    }
    return m;
}
static Mesh make_sphere(int nu, int nv) {
    Mesh m;
    for (int j = 0; j <= nv; j++) for (int i = 0; i <= nu; i++) {
        float t = (float)M_PI * j / nv, p = 2 * (float)M_PI * i / nu;
        float x = sinf(t) * cosf(p), y = cosf(t), z = sinf(t) * sinf(p);
        int l = 80 + (int)(150 * std::max(0.f, 0.5f * x + 0.7f * y + 0.5f * z));
        m.v.push_back({x, y, z, 4.f * i / nu, 2.f * j / nv, rgba(l, l, std::min(255, l + 20), 255)});
    }
    for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++) {
        uint32_t a = j * (nu + 1) + i;
        for (uint32_t k : {a, a + 1, a + nu + 2, a, a + nu + 2, a + nu + 1}) m.i.push_back(k);
    }
    return m;
}
static M4 scale(float x, float y, float z) { M4 r = ident(); r.m[0] = x; r.m[5] = y; r.m[10] = z; return r; }

// cena de jogo em primeira pessoa: terreno sob a câmera (recorte near e banda de guarda), malhas
// densas, texturas BC1/BC3/565 com mipmaps trilineares, folhagem (alpha test), fumaça e HUD
static void scene_game(GpuSim &s, int fr, int W, int H, Scene &o) {
    const int NB = 10, NS = 3, NF = 6, NP = 12;
    if (o.empty()) {
        Tex grass = make_texture(s, 8, 8, gen_grass, KR_WRAP_REPEAT, KR_TEX_BC1, KR_MIP_LINEAR);
        Tex crate = make_texture(s, 7, 7, gen_crate, KR_WRAP_REPEAT, KR_TEX_BC1, KR_MIP_LINEAR);
        Tex brick = make_texture(s, 7, 7, gen_bricks, KR_WRAP_REPEAT, KR_TEX_RGB565, KR_MIP_LINEAR);
        Tex leaf  = make_texture(s, 7, 7, gen_leaf, KR_WRAP_CLAMP, KR_TEX_BC3, KR_MIP_NEAREST);
        Tex smoke = make_texture(s, 6, 6, gen_smoke, KR_WRAP_CLAMP, KR_TEX_BC3, KR_MIP_LINEAR);
        Tex hud   = make_texture(s, 6, 6, gen_checker, KR_WRAP_REPEAT, KR_TEX_RGBA8_TILED);
        const uint32_t w = rgba(255, 255, 255, 255);
        o.push_back({make_terrain(24, 24), ident(), ZOPQ, KR_CULL_BACK, grass.desc, 0});
        for (int k = 0; k < NB; k++) o.push_back({make_cube(), ident(), ZOPQ, KR_CULL_BACK, k & 1 ? brick.desc : crate.desc, 0});
        for (int k = 0; k < NS; k++) o.push_back({make_sphere(20, 14), ident(), ZOPQ, KR_CULL_NONE, brick.desc, 0});
        for (int k = 0; k < NF; k++) o.push_back({make_billboard(0, 0, 0, 1.2f, w), ident(), ZOPQ | KR_ROP_LATEZ, KR_CULL_NONE, leaf.desc, 1});
        for (int k = 0; k < NP; k++) o.push_back({make_billboard(0, 0, 0, 1, rgba(255, 255, 255, 150)), ident(), ZBLEND, KR_CULL_NONE, smoke.desc, 0});
        o.push_back({make_billboard(0, 0, 0, 1, rgba(255, 255, 255, 160)), ident(), ZBLEND, KR_CULL_NONE, hud.desc, 0});
        o.push_back({make_billboard(0, 0, 0, 1, rgba(200, 40, 40, 200)), ident(), ZBLEND, KR_CULL_NONE, 0, 0});
    }
    float cx = 0.3f * fr, cz = 9 - 0.8f * fr, cy = height(cx, cz) + 1.6f;
    M4 vp = mul(persp(1.1f, (float)W / H, 0.1f, 100.0f), mul(rot_x(0.12f), mul(rot_y(0.1f * fr), translate(-cx, -cy, -cz))));
    size_t q = 0;
    o[q++].mvp = vp;
    for (int k = 0; k < NB; k++) {
        float x = -7 + 1.55f * k, z = 3 - (k * 7) % 11, hs = 0.5f + 0.12f * (k % 4);
        o[q++].mvp = mul(vp, mul(translate(x, height(x, z) + hs, z), mul(rot_y(0.5f * k), scale(hs, hs * (1 + (k == 3) * 2), hs))));
    }
    for (int k = 0; k < NS; k++) {
        float x = -3 + 3.2f * k, z = 1.5f - 2 * k;
        o[q++].mvp = mul(vp, mul(translate(x, height(x, z) + 1.4f, z), mul(rot_y(0.3f * fr + k), scale(0.8f, 0.8f, 0.8f))));
    }
    for (int k = 0; k < NF; k++) { float x = -6 + 2.3f * k, z = -2.f - (k * 5) % 7; o[q++].mvp = mul(vp, translate(x, height(x, z) + 1, z)); }
    for (int k = 0; k < NP; k++) { float x = 1.5f + 0.35f * k, z = 0.5f + 0.2f * k; o[q++].mvp = mul(vp, translate(x, 0.8f + 0.25f * k + 0.1f * fr, z)); }
    o[q++].mvp = mul(translate(-0.75f, -0.8f, 0.0f), scale(0.2f, 0.15f, 1));
    o[q++].mvp = mul(translate(0.7f, -0.88f, 0.0f), scale(0.25f, 0.04f, 1));
}
static int t_render(GpuSim &s, const std::string &kdir, int W, int H, int frames, const char *ppm_prefix,
                    void (*build)(GpuSim &, int, int, int, Scene &) = scene_basic) {
    int fails = 0;
    if (!mirror_init()) return 1;
    ElfInfo evs = s.load_kernel(kdir + "/g_vs.elf");
    ElfInfo esu = s.load_kernel(kdir + "/g_setup.elf");
    ElfInfo efs = s.load_kernel(kdir + "/g_fs.elf");

    // render target
    kr_rt_t rt{};
    uint32_t pitch = ((W * 4 + 63) / 64) * 64;
    rt.color_base = s.alloc(pitch * H); rt.color_pitch = pitch; rt.width = W; rt.height = H;
    rt.depth_base = s.alloc(pitch * H); rt.depth_pitch = pitch;
    rt.clear_color = rgba(30, 40, 70, 255); rt.clear_depth = 1.0f;
    rt.flags = KR_RT_CLEAR_COLOR | KR_RT_CLEAR_DEPTH | KR_RT_STORE_DEPTH;
    uint32_t rt_va = s.alloc(64);
    put(s, rt_va, &rt, 64);
    uint32_t pool_size = 1 << 20, pool = s.alloc(pool_size);

    Scene objs;
    build(s, 0, W, H, objs);

    // buffers por objeto
    uint32_t total_slots = 0;
    for (auto &o : objs) total_slots += o.mesh.i.size() / 3;
    const uint32_t OVF = 1024;                   // triângulos extras do recorte
    uint32_t tri_base = s.alloc((total_slots + OVF) * 64), ovf_vary = s.alloc(4 * OVF * sizeof(kr_vary_t)), ovf_ctr = s.alloc(64);
    std::vector<uint32_t> dva(objs.size()), vin(objs.size()), vpos(objs.size()), vary(objs.size()), idx(objs.size());
    uint32_t slot = 0;
    std::vector<uint32_t> first_slot(objs.size());
    for (size_t k = 0; k < objs.size(); k++) {
        auto &m = objs[k].mesh;
        vin[k] = s.alloc(m.v.size() * sizeof(kr_vtx_t));
        put(s, vin[k], m.v.data(), m.v.size() * sizeof(kr_vtx_t));
        idx[k] = s.alloc(m.i.size() * 4);
        put(s, idx[k], m.i.data(), m.i.size() * 4);
        vpos[k] = s.alloc(m.v.size() * sizeof(kr_vpos_t)); vary[k] = s.alloc(m.v.size() * sizeof(kr_vary_t));
        dva[k] = s.alloc(sizeof(kr_draw_t));
        first_slot[k] = slot;
        slot += m.i.size() / 3;
    }

    int ret = 0;
    for (int fr = 0; fr < frames; fr++) {
        build(s, fr, W, H, objs);
        const uint32_t zero[2] = {0, 0};
        put(s, ovf_ctr, zero, 8);
        uint64_t c0 = s.cyc;
        uint32_t i0 = s.perf(KR_PERF_INSTRS), p0 = s.perf(KR_PERF_PIXELS), q0 = s.perf(KR_PERF_QUADS);
        for (size_t k = 0; k < objs.size(); k++) {
            auto &o = objs[k];
            kr_draw_t d{};
            d.nverts = o.mesh.v.size(); d.ntris = o.mesh.i.size() / 3;
            d.vin = vin[k]; d.vpos = vpos[k]; d.vary = vary[k]; d.idx = idx[k];
            d.tri_out = tri_base + 64 * first_slot[k];
            d.rop_state = o.rop; d.cull = o.cull; d.tex = o.tex; d.alpha_test = o.alpha_test;
            d.vp_x = 0; d.vp_y = 0; d.vp_w = W; d.vp_h = H;
            d.tri_base = tri_base; d.ovf_first = total_slots; d.ovf_max = OVF; d.ovf_vary = ovf_vary; d.ovf_vmax = 4 * OVF; d.ovf_ctr = ovf_ctr;
            memcpy(d.mvp, o.mvp.m, 64);
            put(s, dva[k], &d, sizeof d);
            host_run_vs(dva[k], d.nverts);
            host_run_setup(dva[k], d.ntris);
        }
        // todos os vertex shaders sobrepostos, barreira, todos os setups sobrepostos, barreira
        const uint32_t gs = (s.reg_rd(KR_REG_CONFIG) >> 16) & 0xFF;     // 1 warp por workgroup
        for (int pass = 0; pass < 2; pass++)
            for (size_t k = 0; k < objs.size(); k++) {
                uint32_t n = pass ? objs[k].mesh.i.size() / 3 : objs[k].mesh.v.size();
                s.dispatch(pass ? esu.entry : evs.entry, dva[k], (n + gs - 1) / gs, gs, k + 1 < objs.size());
            }
        if (getenv("KR_PROGRESS")) fprintf(stderr, "[%lu] DRAW\n", (unsigned long)s.cyc);
        if (getenv("KR_FASES")) {                 // mede a geometria isolada (perde a sobreposição das fases)
            if (!s.wait_fence(s.fence())) return 1;
            printf("  quadro %d: geometria %lu ciclos, instr=%u\n", fr, (unsigned long)(s.cyc - c0), s.perf(KR_PERF_INSTRS) - i0);
        }
        s.draw(tri_base, total_slots, rt_va, efs.entry, 0, pool, pool_size);
        if (!s.wait_fence(s.fence())) { printf("  quadro %d: fence falhou\n", fr); return 1; }
        uint64_t cyc = s.cyc - c0;
        uint32_t pix = s.perf(KR_PERF_PIXELS) - p0, quads = s.perf(KR_PERF_QUADS) - q0;
        printf("  quadro %d: %dx%d, %u triângulos (+%u do recorte), %lu ciclos, %u quads, %u pixels escritos, instr=%u\n",
               fr, W, H, total_slots, *(uint32_t *)mir(ovf_ctr), (unsigned long)cyc, quads, pix, s.perf(KR_PERF_INSTRS) - i0);

        // registros de triângulo: GPU == host
        int bad = 0;
        if (s.rd32(ovf_ctr) != *(uint32_t *)mir(ovf_ctr)) { printf("  FALHA: contagem de extras difere\n"); bad++; }
        for (uint32_t k = 0; k < total_slots; k++) {
            kr_tri_t g, h;
            s.read(tri_base + 64 * k, &g, 64);
            memcpy(&h, mir(tri_base + 64 * k), 64);
            bool culled = g.state & KR_TRI_CULLED;
            if (culled != (bool)(h.state & KR_TRI_CULLED) || (!culled && memcmp(&g, &h, 44) != 0)) {
                if (bad++ < 3) printf("  FALHA: registro %u difere (gpu x0=%d y0=%d, host x0=%d y0=%d)\n", k, g.x0, g.y0, h.x0, h.y0);
            }
        }
        // imagem: GPU == referência
        std::vector<uint32_t> rc, gc(W * H);
        std::vector<float> rd;
        ref_render(tri_base, total_slots, rt, rc, rd);
        int diff = 0, zdiff = 0;
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                gc[y * W + x] = s.rd32(rt.color_base + y * pitch + 4 * x);
                if (gc[y * W + x] != rc[y * W + x]) { if (diff < 5) printf("  pixel (%d,%d): gpu=%08x ref=%08x\n", x, y, gc[y * W + x], rc[y * W + x]); diff++; }
                if (s.rdf(rt.depth_base + y * pitch + 4 * x) != rd[y * W + x]) zdiff++;
            }
        printf("  quadro %d: registros %s, cor %d/%d pixels diferentes, profundidade %d diferentes\n",
               fr, bad ? "DIFERENTES" : "idênticos", diff, W * H, zdiff);
        if (bad || diff || zdiff) ret = 1;
        if (ppm_prefix) {
            char nm[256];
            snprintf(nm, sizeof nm, "%s_gpu_%d.ppm", ppm_prefix, fr); write_ppm(nm, gc, W, H);
            snprintf(nm, sizeof nm, "%s_ref_%d.ppm", ppm_prefix, fr); write_ppm(nm, rc, W, H);
        }
    }
    return ret | fails;
}

// confere um quadro feito fora deste testbench (SoC com CPU): refaz vértices, setup e imagem
// a partir da memória da GPU gravada em arquivo (VA 0x01000000 em diante)
static int t_memcheck(const char *path, const char *ppm_prefix) {
    if (!mirror_init()) return 1;
    FILE *f = fopen(path, "rb");
    size_t n = f ? fread(mir(MIR_LO), 1, 48u << 20, f) : 0;
    if (f) fclose(f);
    const uint32_t *k = (const uint32_t *)mir(0x01F00000);
    if (n != 48u << 20 || k[0] != 0x4B434845) { fprintf(stderr, "%s: descrição do quadro ausente\n", path); return 1; }
    const kr_rt_t rt = *(const kr_rt_t *)mir(k[1]);
    const uint32_t tris = k[2], ntri = k[3], draws = k[4], ndraw = k[5], ctr = k[6];
    std::vector<kr_tri_t> gt((kr_tri_t *)mir(tris), (kr_tri_t *)mir(tris) + ntri);
    int W = rt.width, H = rt.height, bad = 0, diff = 0;
    std::vector<uint32_t> gc(W * H), rc;
    std::vector<float> rd;
    for (int y = 0; y < H; y++) memcpy(&gc[y * W], mir(rt.color_base + y * rt.color_pitch), 4 * W);
    const uint32_t extra = *(uint32_t *)mir(ctr);
    memset(mir(ctr), 0, 8);
    memset(mir(tris), 0, ntri * sizeof(kr_tri_t));
    for (uint32_t d = 0; d < ndraw; d++) {
        const kr_draw_t *dr = (const kr_draw_t *)mir(draws) + d;
        host_run_vs(draws + d * sizeof(kr_draw_t), dr->nverts);
        host_run_setup(draws + d * sizeof(kr_draw_t), dr->ntris);
    }
    if (extra != *(uint32_t *)mir(ctr)) bad++;
    for (uint32_t t = 0; t < ntri; t++) {
        const kr_tri_t *h = (const kr_tri_t *)mir(tris) + t;
        bool c = h->state & KR_TRI_CULLED;
        if (c != (bool)(gt[t].state & KR_TRI_CULLED) || (!c && memcmp(h, &gt[t], 44))) bad++;
    }
    ref_render(tris, ntri, rt, rc, rd);
    size_t drawn = 0;
    for (int i = 0; i < W * H; i++) { diff += gc[i] != rc[i]; drawn += rc[i] != rt.clear_color; }
    printf("memcheck: %dx%d, %u triângulos (+%u do recorte), %zu pixels cobertos; %d registros e %d pixels diferentes: %s\n",
           W, H, ntri, extra, drawn, bad, diff, bad || diff || !drawn ? "FALHA" : "OK");
    if (ppm_prefix) { std::string p = ppm_prefix; write_ppm((p + "_gpu.ppm").c_str(), gc, W, H); write_ppm((p + "_ref.ppm").c_str(), rc, W, H); }
    return bad || diff || !drawn;
}
