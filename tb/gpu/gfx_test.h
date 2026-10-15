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
int  host_fs_shade(uint32_t attr, float l1, float l2, uint32_t *out);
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

struct Tex { uint32_t desc; };
static Tex make_texture(GpuSim &s, int lw, int lh, uint32_t (*gen)(int, int), uint32_t wrap) {
    int w = 1 << lw, h = 1 << lh;
    uint32_t base = s.alloc(w * h * 4, 64);
    std::vector<uint32_t> px(w * h);
    for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) px[y * w + x] = gen(x, y);
    put(s, base, px.data(), px.size() * 4);
    kr_tex_t d{};
    d.base = base;
    d.cfg = KR_TEX_CFG(lw, lh, 1, wrap, wrap, 1, KR_MIP_NONE);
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
    for (uint32_t s = 0; s < nslots; s++) {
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
                float l1 = (float)E[1] * t->inv_area, l2 = (float)E[2] * t->inv_area;
                float z = fmaf(l2, dz2, fmaf(l1, dz1, t->z0));
                if (std::isnan(z) || std::signbit(z)) z = 0; else if (z > 1) z = 1;
                float &d = dep[py * W + px];
                if ((st & KR_ROP_ZTEST) && !(st & KR_ROP_LATEZ)) {
                    if (!zcmp(st & 7, z, d)) continue;
                    if (st & KR_ROP_ZWRITE) d = z;
                }
                uint32_t c;
                if (!host_fs_shade(t->user[0], l1, l2, &c)) continue;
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
struct DrawObj { Mesh mesh; M4 model; uint32_t rop; uint32_t cull; uint32_t tex; uint32_t alpha_test; };

static int t_render(GpuSim &s, const std::string &kdir, int W, int H, int frames, const char *ppm_prefix) {
    int fails = 0;
    if (!mirror_init()) return 1;
    ElfInfo evs = s.load_kernel(kdir + "/g_vs.elf");
    ElfInfo esu = s.load_kernel(kdir + "/g_setup.elf");
    ElfInfo efs = s.load_kernel(kdir + "/g_fs.elf");

    Tex checker = make_texture(s, 6, 6, gen_checker, KR_WRAP_REPEAT);
    Tex bricks  = make_texture(s, 5, 5, gen_bricks, KR_WRAP_REPEAT);
    Tex holes   = make_texture(s, 5, 5, gen_holes, KR_WRAP_REPEAT);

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

    const uint32_t zopq = KR_ROP_ZFUNC(KR_Z_LESS) | KR_ROP_ZTEST | KR_ROP_ZWRITE;
    std::vector<DrawObj> objs;
    objs.push_back({make_ground(), ident(), zopq, KR_CULL_NONE, checker.desc, 0});
    objs.push_back({make_cube(), ident(), zopq, KR_CULL_BACK, bricks.desc, 0});
    objs.push_back({make_billboard(2.6f, 1.2f, 0.5f, 1.1f, rgba(255, 255, 255, 255)), ident(),
                    zopq | KR_ROP_LATEZ, KR_CULL_NONE, holes.desc, 1});
    objs.push_back({make_billboard(-0.6f, 0.9f, 1.6f, 1.0f, rgba(80, 160, 255, 140)), ident(),
                    KR_ROP_ZFUNC(KR_Z_LESS) | KR_ROP_ZTEST | KR_ROP_BLEND | KR_ROP_SRC(KR_BF_SRC_ALPHA) |
                    KR_ROP_DST(KR_BF_INV_SRC_ALPHA), KR_CULL_NONE, 0, 0});

    // buffers por objeto
    uint32_t total_slots = 0;
    for (auto &o : objs) total_slots += 2 * o.mesh.i.size() / 3;
    uint32_t tri_base = s.alloc(total_slots * 64);
    std::vector<uint32_t> dva(objs.size()), vin(objs.size()), vout(objs.size()), idx(objs.size()), attr(objs.size());
    uint32_t slot = 0;
    std::vector<uint32_t> first_slot(objs.size());
    for (size_t k = 0; k < objs.size(); k++) {
        auto &m = objs[k].mesh;
        vin[k] = s.alloc(m.v.size() * sizeof(kr_vtx_t));
        put(s, vin[k], m.v.data(), m.v.size() * sizeof(kr_vtx_t));
        idx[k] = s.alloc(m.i.size() * 4);
        put(s, idx[k], m.i.data(), m.i.size() * 4);
        vout[k] = s.alloc(m.v.size() * sizeof(kr_vout_t));
        attr[k] = s.alloc((m.i.size() / 3) * 2 * sizeof(kr_attr_t));
        dva[k] = s.alloc(sizeof(kr_draw_t));
        first_slot[k] = slot;
        slot += 2 * m.i.size() / 3;
    }

    M4 proj = persp(1.0f, (float)W / H, 0.5f, 60.0f);
    int ret = 0;
    for (int fr = 0; fr < frames; fr++) {
        float ang = 0.6f + 0.35f * fr;
        M4 view = mul(rot_x(0.35f), translate(0, -2.2f, -7.5f));
        objs[1].model = mul(translate(0, 1.3f, 0), mul(rot_y(ang), rot_x(0.4f * ang)));
        uint64_t c0 = s.cyc;
        uint32_t i0 = s.perf(KR_PERF_INSTRS), p0 = s.perf(KR_PERF_PIXELS), q0 = s.perf(KR_PERF_QUADS);
        for (size_t k = 0; k < objs.size(); k++) {
            auto &o = objs[k];
            kr_draw_t d{};
            d.nverts = o.mesh.v.size(); d.ntris = o.mesh.i.size() / 3;
            d.vin = vin[k]; d.vout = vout[k]; d.idx = idx[k];
            d.tri_out = tri_base + 64 * first_slot[k]; d.attr_out = attr[k];
            d.rop_state = o.rop; d.cull = o.cull; d.tex = o.tex; d.alpha_test = o.alpha_test;
            d.vp_x = 0; d.vp_y = 0; d.vp_w = W; d.vp_h = H;
            M4 mvp = mul(proj, mul(view, o.model));
            memcpy(d.mvp, mvp.m, 64);
            put(s, dva[k], &d, sizeof d);
            uint32_t gs = std::min(64u, s.max_group);
            if (getenv("KR_PROGRESS")) fprintf(stderr, "[%lu] draw %zu: dispatch VS/setup\n", (unsigned long)s.cyc, k);
            s.dispatch(evs.entry, dva[k], (d.nverts + gs - 1) / gs, gs);
            s.dispatch(esu.entry, dva[k], (d.ntris + gs - 1) / gs, gs);
            host_run_vs(dva[k], d.nverts);
            host_run_setup(dva[k], d.ntris);
        }
        if (getenv("KR_PROGRESS")) fprintf(stderr, "[%lu] DRAW\n", (unsigned long)s.cyc);
        s.draw(tri_base, total_slots, rt_va, efs.entry, 0, pool, pool_size);
        if (!s.wait_fence(s.fence())) { printf("  quadro %d: fence falhou\n", fr); return 1; }
        uint64_t cyc = s.cyc - c0;
        uint32_t pix = s.perf(KR_PERF_PIXELS) - p0, quads = s.perf(KR_PERF_QUADS) - q0;
        printf("  quadro %d: %dx%d, %u slots de triângulo, %lu ciclos, %u quads, %u pixels escritos, instr=%u\n",
               fr, W, H, total_slots, (unsigned long)cyc, quads, pix, s.perf(KR_PERF_INSTRS) - i0);

        // registros de triângulo: GPU == host
        int bad = 0;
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
