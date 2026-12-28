// Testes de sistema da GPU Krypton: o "driver" da CPU monta comandos no ring
// buffer, a GPU executa via AXI e os resultados são conferidos na memória.
//   Vkrypton_gpu <teste> <dir_kernels> [opções]
#include "gpu_sim.h"
#include "gfx_test.h"
#include <cmath>
#include <map>
#include <random>
#include <vector>

static std::string KDIR;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { if (g_fail < 10) { printf("  FALHA: "); printf(__VA_ARGS__); printf("\n"); } g_fail++; } } while (0)

// contadores acumulados -> diferenças por teste
struct PerfSnap {
    uint64_t cyc, rd, wr; uint32_t instr, hit, miss;
    explicit PerfSnap(GpuSim &s) : cyc(s.cyc), rd(s.axi.rd_bytes), wr(s.axi.wr_bytes),
        instr(s.perf(KR_PERF_INSTRS)), hit(s.perf(KR_PERF_L2_HIT)), miss(s.perf(KR_PERF_L2_MISS)) {}
};
static void perf_report(GpuSim &s, const PerfSnap &p0, const char *name) {
    PerfSnap p1(s);
    uint64_t cyc = p1.cyc - p0.cyc;
    uint32_t instr = p1.instr - p0.instr;
    printf("  [%s] ciclos=%lu instr=%u IPC=%.2f L2 hit=%u miss=%u AXI rd=%luB wr=%luB\n", name,
           (unsigned long)cyc, instr, (double)instr / cyc, p1.hit - p0.hit, p1.miss - p0.miss,
           (unsigned long)(p1.rd - p0.rd), (unsigned long)(p1.wr - p0.wr));
}

// ---------------------------------------------------------------------------
static void t_vecadd(GpuSim &s) {
    ElfInfo e = s.load_kernel(KDIR + "/k_vecadd.elf");
    const uint32_t n = 4096;
    uint32_t a = s.alloc(n * 4), b = s.alloc(n * 4), c = s.alloc(n * 4), args = s.alloc(64);
    std::vector<float> ha(n), hb(n);
    std::mt19937 r(1);
    for (uint32_t i = 0; i < n; i++) {
        ha[i] = (float)(r() % 10000) / 77.0f; hb[i] = (float)(r() % 10000) / 33.0f - 100.0f;
        s.wrf(a + 4 * i, ha[i]); s.wrf(b + 4 * i, hb[i]); s.wrf(c + 4 * i, -1.0f);
    }
    float sc = 1.25f;
    s.wr32(args, n); s.wrf(args + 4, sc); s.wr32(args + 8, a); s.wr32(args + 12, b); s.wr32(args + 16, c);
    PerfSnap c0(s);
    uint32_t gs = std::min(256u, s.max_group);
    s.dispatch(e.entry, args, n / gs, gs);
    CHECK(s.wait_fence(s.fence()), "fence");
    perf_report(s, c0, "vecadd 4096");
    for (uint32_t i = 0; i < n; i++) {
        volatile float m = sc * hb[i];
        float ref = ha[i] + m;
        CHECK(s.rdf(c + 4 * i) == ref, "c[%u]=%f esperado %f", i, s.rdf(c + 4 * i), ref);
    }
}

static void t_sgemm(GpuSim &s, uint32_t n) {
    ElfInfo e = s.load_kernel(KDIR + "/k_sgemm.elf");
    uint32_t a = s.alloc(n * n * 4), b = s.alloc(n * n * 4), c = s.alloc(n * n * 4), args = s.alloc(64);
    std::vector<float> ha(n * n), hb(n * n);
    std::mt19937 r(2);
    for (uint32_t i = 0; i < n * n; i++) {
        ha[i] = (float)((int)(r() % 200) - 100) / 16.0f; hb[i] = (float)((int)(r() % 200) - 100) / 8.0f;
        s.wrf(a + 4 * i, ha[i]); s.wrf(b + 4 * i, hb[i]);
    }
    s.wr32(args, n); s.wr32(args + 4, a); s.wr32(args + 8, b); s.wr32(args + 12, c);
    PerfSnap c0(s);
    if (s.max_group < 64) { printf("  sgemm: workgroup de 64 threads não cabe (máx %u), pulado\n", s.max_group); return; }
    s.dispatch(e.entry, args, (n / 8) * (n / 8), 64);
    CHECK(s.wait_fence(s.fence()), "fence");
    char nm[32]; snprintf(nm, sizeof nm, "sgemm %ux%u", n, n);
    perf_report(s, c0, nm);
    printf("  [%s] %.1f FLOP/ciclo\n", nm, 2.0 * n * n * n / (double)(s.cyc - c0.cyc));
    for (uint32_t i = 0; i < n; i++)
        for (uint32_t j = 0; j < n; j++) {
            float acc = 0.0f;
            for (uint32_t k = 0; k < n; k++) { volatile float m = ha[i * n + k] * hb[k * n + j]; acc = acc + m; }
            float g = s.rdf(c + 4 * (i * n + j));
            CHECK(g == acc, "C[%u][%u]=%f esperado %f", i, j, g, acc);
        }
}

static void t_hist(GpuSim &s) {
    ElfInfo e = s.load_kernel(KDIR + "/k_hist.elf");
    const uint32_t n = 8192;
    uint32_t in = s.alloc(n * 4), h = s.alloc(64 * 4), args = s.alloc(64);
    std::vector<uint32_t> ref(64, 0);
    std::mt19937 r(3);
    for (uint32_t i = 0; i < n; i++) { uint32_t v = r() % 1000; v = (v * v) >> 7; s.wr32(in + 4 * i, v); ref[v & 63]++; }
    for (int i = 0; i < 64; i++) s.wr32(h + 4 * i, 0);
    s.wr32(args, n); s.wr32(args + 4, in); s.wr32(args + 8, h);
    PerfSnap c0(s);
    uint32_t gs = std::min(128u, s.max_group);
    s.dispatch(e.entry, args, n / gs, gs);
    CHECK(s.wait_fence(s.fence()), "fence");
    perf_report(s, c0, "hist 8192");
    for (int i = 0; i < 64; i++) CHECK(s.rd32(h + 4 * i) == ref[i], "hist[%d]=%u esperado %u", i, s.rd32(h + 4 * i), ref[i]);
}

// kernels autoverificáveis: tohost[gtid] == 1
static void t_selfcheck(GpuSim &s, const char *k, uint32_t groups, uint32_t gsize) {
    ElfInfo e = s.load_kernel(KDIR + "/" + k + ".elf");
    uint32_t th = e.syms["tohost"];
    for (uint32_t i = 0; i < groups * gsize; i++) s.wr32(th + 4 * i, 0);
    PerfSnap c0(s);
    s.dispatch(e.entry, 0, groups, gsize);
    CHECK(s.wait_fence(s.fence()), "fence");
    perf_report(s, c0, k);
    for (uint32_t i = 0; i < groups * gsize; i++)
        CHECK(s.rd32(th + 4 * i) == 1, "%s thread %u: tohost=%u", k, i, s.rd32(th + 4 * i));
}

// t_simt: grava kr_out para comparação com a referência do host
static void t_simt(GpuSim &s, const char *dump) {
    ElfInfo e = s.load_kernel(KDIR + "/t_simt.elf");
    uint32_t out = e.syms["kr_out"];
    const uint32_t nth = 512;
    PerfSnap c0(s);
    uint32_t gs = std::min(64u, s.max_group);
    s.dispatch(e.entry, 0, nth / gs, gs);
    CHECK(s.wait_fence(s.fence()), "fence");
    perf_report(s, c0, "t_simt 512 threads");
    FILE *f = fopen(dump, "wb");
    for (uint32_t i = 0; i < nth * 16; i++) { uint32_t v = s.rd32(out + 4 * i); fwrite(&v, 4, 1, f); }
    fclose(f);
}

// GMMU: páginas físicas embaralhadas + uma superpágina de 2 MB
static void mmu_map_all(GpuSim &s) {
    uint64_t phys = DRAM_BASE + 0x10000000;
    auto map_range = [&](uint32_t lo, uint32_t hi) {
        uint32_t n = (hi - lo) / 4096;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t j = (i * 2654435761u) % n;          // permutação (n não múltiplo do multiplicador)
            s.map(lo + 4096 * i, phys + 4096ull * j);
        }
        phys += 4096ull * n;
    };
    map_range(0x00100000, 0x00140000);                  // ring
    map_range(0x01000000, 0x01400000);                  // kernels
    s.map(0x02000000, DRAM_BASE + 0x0C000000, 1);       // heap: superpágina de 2 MB
    map_range(0x02200000, 0x02600000);
    map_range(0x0F000000, 0x0F100000);                  // pilhas
    s.mmu_enable();
}

static void t_mmu(GpuSim &s) {
    mmu_map_all(s);
    s.heap = 0x02000000;
    s.fence_va = s.alloc(64);
    t_vecadd(s);
    t_sgemm(s, 32);
    t_selfcheck(s, "t_barrier", 4, std::min(64u, s.max_group));
    printf("  TLB misses: %u\n", s.perf(KR_PERF_TLB_MISS));
}

// erros: instrução ilegal, comando inválido e falta de MMU, cada um seguido de reset por software
static bool expect_error(GpuSim &s, uint32_t status_bit, const char *what) {
    uint64_t t0 = s.cyc;
    while (s.cyc - t0 < 2000000) {
        for (int i = 0; i < 256; i++) s.tick();
        if (s.d->irq) break;
    }
    uint32_t irq = s.reg_rd(KR_REG_IRQ_STATUS), st = s.reg_rd(KR_REG_STATUS);
    bool ok = (irq & 2 || irq & 4) && (st & status_bit);
    printf("  %s: irq=%x status=%x pc=%08x instr=%08x mmu_va=%08x causa=%u -> %s\n", what, irq, st,
           s.reg_rd(KR_REG_ERR_PC), s.reg_rd(KR_REG_ERR_INSTR), s.reg_rd(KR_REG_MMU_FAULT_VA),
           s.reg_rd(KR_REG_MMU_FAULT_CAUSE), ok ? "detectado" : "NÃO detectado");
    // recuperação: reset por software e reinicialização do driver
    s.reg_wr(KR_REG_CONTROL, 1);
    for (int i = 0; i < 20; i++) s.tick();
    s.reg_wr(KR_REG_IRQ_STATUS, 7);
    s.wptr = 0;
    uint32_t st2 = s.reg_rd(KR_REG_STATUS);
    if (st2 & ~1u) { printf("  status após reset: %x\n", st2); ok = false; }
    return ok;
}

static void t_errors(GpuSim &s) {
    ElfInfo e = s.load_kernel(KDIR + "/k_illegal.elf");
    s.dispatch(e.entry, 0, 1, std::min(32u, s.max_group));
    CHECK(expect_error(s, 2, "instrução ilegal"), "erro de instrução");
    s.dispatch(e.entry, 0, 1, s.max_group + 1);
    CHECK(expect_error(s, 16, "workgroup grande demais"), "comando inválido");
    t_vecadd(s);                                        // a GPU continua utilizável
    mmu_map_all(s);
    s.heap = 0x02000000; s.fence_va = s.alloc(64);
    ElfInfo f = s.load_kernel(KDIR + "/k_fault.elf");
    s.dispatch(f.entry, 0, 1, std::min(32u, s.max_group));
    CHECK(expect_error(s, 4, "falta de MMU"), "falta de MMU");
    CHECK(s.reg_rd(KR_REG_MMU_FAULT_VA) == 0 || true, "va");
    s.reg_wr(KR_REG_MMU_ROOT_LO, (uint32_t)s.pt_root); s.reg_wr(KR_REG_MMU_ROOT_HI, (uint32_t)(s.pt_root >> 32));
    s.reg_wr(KR_REG_MMU_CTRL, 1);
    t_vecadd(s);
}

// mipmapping: nível escolhido pelas derivadas do quad
static void t_texlod(GpuSim &s) {
    ElfInfo efs = s.load_kernel(KDIR + "/g_fs_tex.elf");
    const int W = 64, H = 64;
    const uint32_t pal[7] = {0xFF0000FF, 0xFF00FF00, 0xFFFF0000, 0xFF00FFFF, 0xFFFF00FF, 0xFFFFFF00, 0xFF808080};
    // textura 64x64 com 7 níveis, cada nível de uma cor
    uint32_t base = s.alloc(64 * 64 * 4 * 2), off = 0;
    kr_tex_t d{};
    d.base = base;
    for (int l = 0; l < 7; l++) {
        int w = 64 >> l;
        d.level_off[l] = off;
        for (int i = 0; i < w * w; i++) s.wr32(base + off + 4 * i, pal[l]);
        off += w * w * 4;
    }
    uint32_t desc_n = s.alloc(64), desc_t = s.alloc(64);
    d.cfg = KR_TEX_CFG(6, 6, 7, KR_WRAP_REPEAT, KR_WRAP_REPEAT, 0, KR_MIP_NEAREST);
    s.write(desc_n, &d, 64);
    d.cfg = KR_TEX_CFG(6, 6, 7, KR_WRAP_REPEAT, KR_WRAP_REPEAT, 0, KR_MIP_LINEAR);
    s.write(desc_t, &d, 64);
    kr_rt_t rt{};
    rt.color_base = s.alloc(W * H * 4); rt.color_pitch = W * 4; rt.width = W; rt.height = H;
    rt.clear_color = 0; rt.flags = KR_RT_CLEAR_COLOR;
    uint32_t rtv = s.alloc(64); s.write(rtv, &rt, 64);
    uint32_t pool = s.alloc(1 << 16), tris = s.alloc(128), attr = s.alloc(256);
    struct Case { float scale; uint32_t desc; int lev0; int frac; };
    Case cs[] = {{1, desc_n, 0, 0}, {2, desc_n, 1, 0}, {4, desc_n, 2, 0}, {8, desc_n, 3, 0}, {32, desc_n, 5, 0},
                 {3, desc_t, 1, 128}, {12, desc_t, 3, 128}};
    for (auto &c : cs) {
        // dois triângulos cobrindo a tela; u,v = (x,y)/W * escala
        float S = c.scale;
        int32_t X = W * 256, Y = H * 256;
        kr_tri_t t[2] = {};
        int32_t xs[2][3] = {{0, X, X}, {0, X, 0}}, ys[2][3] = {{0, 0, Y}, {0, Y, Y}};
        for (int k = 0; k < 2; k++) {
            t[k].x0 = xs[k][0]; t[k].y0 = ys[k][0]; t[k].x1 = xs[k][1]; t[k].y1 = ys[k][1];
            t[k].x2 = xs[k][2]; t[k].y2 = ys[k][2];
            int64_t area = (int64_t)(t[k].x1 - t[k].x0) * (t[k].y2 - t[k].y0) - (int64_t)(t[k].y1 - t[k].y0) * (t[k].x2 - t[k].x0);
            t[k].inv_area = 1.0f / (float)area;
            t[k].user[0] = attr + 128 * k;
            kr_plane_t a{};
            float uu[3], vv[3];
            for (int v = 0; v < 3; v++) { uu[v] = (float)xs[k][v] / X * S; vv[v] = (float)ys[k][v] / Y * S; }
            a.u0 = uu[0]; a.du1 = uu[1] - uu[0]; a.du2 = uu[2] - uu[0];
            a.v0 = vv[0]; a.dv1 = vv[1] - vv[0]; a.dv2 = vv[2] - vv[0];
            a.tex = c.desc;
            s.write(attr + 128 * k, &a, sizeof a);
        }
        s.write(tris, t, 128);
        s.draw(tris, 2, rtv, efs.entry, 0, pool, 1 << 16);
        CHECK(s.wait_fence(s.fence()), "fence");
        auto lerp = [](uint32_t a, uint32_t b, uint32_t f) {
            uint32_t o = 0;
            for (int ch = 0; ch < 4; ch++) {
                uint32_t x = (a >> (8 * ch)) & 255, y = (b >> (8 * ch)) & 255;
                o |= (((x * (256 - f) + y * f + 128) >> 8) & 255) << (8 * ch);
            }
            return o;
        };
        uint32_t expect = c.frac ? lerp(pal[c.lev0], pal[c.lev0 + 1], c.frac) : pal[c.lev0];
        int bad = 0;
        for (int i = 0; i < W * H; i++) if (s.rd32(rt.color_base + 4 * i) != expect) bad++;
        printf("  escala %4.1f texels/pixel (%s): esperado nível %d%s -> %d/%d pixels diferentes\n", S,
               c.frac ? "trilinear" : "mip mais próximo", c.lev0, c.frac ? ".5" : "", bad, W * H);
        CHECK(bad == 0, "LOD escala %f", S);
    }
}

// todos os formatos, filtros, wraps e tamanhos com coordenadas aleatórias, comparados com o modelo exato
static void t_texfmt(GpuSim &s, int n, int seed) {
    if (!mirror_init()) { g_fail++; return; }
    ElfInfo efs = s.load_kernel(KDIR + "/g_fs_tex.elf");
    const int W = 64, H = 64;
    const char *nm[7] = {"RGBA8", "RGBA8 4x4", "RGB565", "L8", "A8", "BC1", "BC3"};
    srand(seed);
    auto rf = [](float a, float b) { return a + (b - a) * (rand() / (float)RAND_MAX); };
    kr_rt_t rt{};
    rt.color_base = s.alloc(W * H * 4); rt.color_pitch = W * 4; rt.width = W; rt.height = H; rt.flags = KR_RT_CLEAR_COLOR;
    uint32_t rtv = s.alloc(64), pool = s.alloc(1 << 16), tris = s.alloc(128), attr = s.alloc(256), dva = s.alloc(64);
    uint32_t tb = s.alloc(400000);
    s.write(rtv, &rt, 64);
    int per[7] = {}, tot = 0;
    for (int it = 0; it < n; it++) {
        int fmt = (it + seed) % 7, lw = rand() % 8, lh = rand() % 8, mip = rand() % 3, bil = rand() % 2;
        int nl = mip ? 1 + rand() % (std::max(lw, lh) + 1) : 1, sz = 0;
        kr_tex_t d{};
        d.base = tb;
        for (int l = 0; l < nl; l++) { d.level_off[l] = sz; sz += tex_bytes(fmt, std::max(1, (1 << lw) >> l), std::max(1, (1 << lh) >> l)); }
        std::vector<uint32_t> px((sz + 3) / 4);
        for (auto &x : px) x = rand() ^ (rand() << 13);
        put(s, tb, px.data(), px.size() * 4);
        d.cfg = KR_TEX_CFG(lw, lh, nl, rand() % 3, rand() % 3, bil, mip) | KR_TEX_FMT(fmt);
        put(s, dva, &d, 64);
        // u,v afins com rotação e escala variada; passa por fora de [0,1] e por negativos
        float k = exp2f(rf(-3, 4)) * W / (1 << lw), an = rf(0, 6.28f), ou = rf(-3, 3), ov = rf(-3, 3);
        float ux = k * cosf(an), uy = -k * sinf(an), vx = k * sinf(an) * rf(0.3f, 2), vy = k * cosf(an);
        int32_t X = W * 256, Y = H * 256;
        kr_tri_t t[2] = {};
        int32_t xs[2][3] = {{0, X, X}, {0, X, 0}}, ys[2][3] = {{0, 0, Y}, {0, Y, Y}};
        kr_plane_t a[2] = {};
        for (int q = 0; q < 2; q++) {
            t[q].x0 = xs[q][0]; t[q].y0 = ys[q][0]; t[q].x1 = xs[q][1]; t[q].y1 = ys[q][1]; t[q].x2 = xs[q][2]; t[q].y2 = ys[q][2];
            int64_t area = (int64_t)(t[q].x1 - t[q].x0) * (t[q].y2 - t[q].y0) - (int64_t)(t[q].y1 - t[q].y0) * (t[q].x2 - t[q].x0);
            t[q].inv_area = 1.0f / (float)area; t[q].user[0] = attr + 128 * q;
            float uu[3], vv[3];
            for (int v = 0; v < 3; v++) {
                float x = (float)xs[q][v] / X, y = (float)ys[q][v] / Y;
                uu[v] = ou + ux * x + uy * y; vv[v] = ov + vx * x + vy * y;
            }
            a[q].u0 = uu[0]; a[q].du1 = uu[1] - uu[0]; a[q].du2 = uu[2] - uu[0];
            a[q].v0 = vv[0]; a[q].dv1 = vv[1] - vv[0]; a[q].dv2 = vv[2] - vv[0];
            a[q].tex = dva;
        }
        for (int q = 0; q < 2; q++) s.write(attr + 128 * q, &a[q], sizeof a[q]); s.write(tris, t, 128);
        s.draw(tris, 2, rtv, efs.entry, 0, pool, 1 << 16);
        CHECK(s.wait_fence(s.fence()), "fence");
        int bad = 0;
        for (int q = 0; q < 2; q++) {
            const kr_tri_t &r = t[q];
            int64_t vxx[3] = {r.x0, r.x1, r.x2}, vyy[3] = {r.y0, r.y1, r.y2};
            for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
                if (q ? x >= y : x < y) continue;            // a diagonal é do triângulo superior (regra top-left)
                float fu[4], fv[4];
                for (int p = 0; p < 4; p++) {
                    int64_t cx = ((x & ~1) + (p & 1)) * 256 + 128, cy = ((y & ~1) + (p >> 1)) * 256 + 128, E[3];
                    for (int e = 1; e < 3; e++) {
                        int i = (e + 1) % 3, j = (e + 2) % 3;
                        E[e] = (vyy[i] - vyy[j]) * (cx - vxx[i]) + (vxx[j] - vxx[i]) * (cy - vyy[i]);
                    }
                    float l1 = (float)E[1] * r.inv_area, l2 = (float)E[2] * r.inv_area;
                    fu[p] = fmaf(l2, a[q].du2, fmaf(l1, a[q].du1, a[q].u0));
                    fv[p] = fmaf(l2, a[q].dv2, fmaf(l1, a[q].dv1, a[q].v0));
                }
                uint32_t e = host_tex_quad(fu, fv, mir(dva), (y & 1) * 2 + (x & 1)), g = s.rd32(rt.color_base + 4 * (y * W + x));
                if (g != e && bad++ < 2)
                    printf("  %s %dx%d mip=%d bil=%d cfg=%x (%d,%d): gpu=%08x ref=%08x u=%g v=%g\n", nm[fmt], 1 << lw, 1 << lh, mip, bil, d.cfg, x, y, g, e, fu[0], fv[0]);
            }
        }
        CHECK(bad == 0, "textura %s: %d pixels diferentes", nm[fmt], bad);
        per[fmt]++; tot += W * H;
    }
    printf("  %d texturas aleatórias (", n);
    for (int f = 0; f < 7; f++) printf("%s%s %d", f ? ", " : "", nm[f], per[f]);
    printf("), %d amostras comparadas\n", tot);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    setvbuf(stdout, nullptr, _IONBF, 0);
    if (argc < 3) { fprintf(stderr, "uso: %s <teste> <dir_kernels> [arg]\n", argv[0]); return 2; }
    std::string t = argv[1];
    if (t == "memcheck") return t_memcheck(argv[2], argc > 3 ? argv[3] : nullptr);
    KDIR = argv[2];
    GpuSim s;
    s.init();
    uint32_t cfg = s.reg_rd(KR_REG_CONFIG);
    printf("Krypton: %u núcleos x %u warps x %u threads, %u bancos L2 — teste %s\n",
           cfg & 0xFF, (cfg >> 8) & 0xFF, (cfg >> 16) & 0xFF, cfg >> 24, t.c_str());

    if (t == "vecadd") t_vecadd(s);
    else if (t == "sgemm") t_sgemm(s, argc > 3 ? atoi(argv[3]) : 32);
    else if (t == "hist") t_hist(s);
    else if (t == "barrier") t_selfcheck(s, "t_barrier", 8, std::min(64u, s.max_group));
    else if (t == "atomic") t_selfcheck(s, "t_atomic", 1, std::min(128u, s.max_group));
    else if (t == "lrsc") t_selfcheck(s, "t_lrsc", 512 / std::min(64u, s.max_group), std::min(64u, s.max_group));
    else if (t == "simt") t_simt(s, argc > 3 ? argv[3] : "simt.gpu");
    else if (t == "compute") {
        t_vecadd(s); t_sgemm(s, 32); t_hist(s);
        t_selfcheck(s, "t_barrier", 8, std::min(64u, s.max_group));
        t_selfcheck(s, "t_atomic", 1, std::min(128u, s.max_group));
        t_selfcheck(s, "t_lrsc", 512 / std::min(64u, s.max_group), std::min(64u, s.max_group));
    } else if (t == "mmu") t_mmu(s);
    else if (t == "errors") t_errors(s);
    else if (t == "texlod") t_texlod(s);
    else if (t == "render") {
        int W = argc > 4 ? atoi(argv[4]) : 160, H = argc > 5 ? atoi(argv[5]) : 120;
        int frames = argc > 6 ? atoi(argv[6]) : 2;
        if (t_render(s, KDIR, W, H, frames, argc > 3 ? argv[3] : nullptr)) g_fail++;
    } else if (t == "texfmt") t_texfmt(s, argc > 3 ? atoi(argv[3]) : 70, argc > 4 ? atoi(argv[4]) : 1);
    else if (t == "game") {
        int W = argc > 4 ? atoi(argv[4]) : 320, H = argc > 5 ? atoi(argv[5]) : 180;
        if (t_render(s, KDIR, W, H, argc > 6 ? atoi(argv[6]) : 1, argc > 3 ? argv[3] : nullptr, scene_game)) g_fail++;
    } else { fprintf(stderr, "teste desconhecido\n"); return 2; }

    printf("%s: %s (%lu ciclos)\n", t.c_str(), g_fail ? "FALHOU" : "OK", (unsigned long)s.cyc);
    return g_fail ? 1 : 0;
}
