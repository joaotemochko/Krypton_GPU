// Teste aleatório das operações binary32 da Krypton contra a FPU do host.
#include "Vfp_unit_top.h"
#include "verilated.h"
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>

static Vfp_unit_top *dut;
static std::mt19937_64 rng(12345);
static long errors = 0, checks = 0;

static float u2f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static bool isnanu(uint32_t u) { return ((u >> 23) & 0xFF) == 0xFF && (u & 0x7FFFFF); }

#define BAR(x) asm volatile("" : "+m"(x))
static const int host_rm[4] = {FE_TONEAREST, FE_TOWARDZERO, FE_DOWNWARD, FE_UPWARD};

static uint32_t rand_fp() {
    static const uint32_t specials[] = {0x00000000, 0x80000000, 0x7F800000, 0xFF800000, 0x7FC00000,
                                        0x7F800001, 0x00000001, 0x80000001, 0x007FFFFF, 0x00800000,
                                        0x7F7FFFFF, 0xFF7FFFFF, 0x3F800000, 0xBF800000, 0x4B000000,
                                        0x4F000000, 0xCF000000, 0x4F800000, 0x3F000000, 0x3FC00000};
    uint64_t r = rng();
    switch (r & 7) {
    case 0: return specials[(r >> 8) % (sizeof(specials) / 4)];
    case 1: return (uint32_t)(r >> 32) & 0x807FFFFF;                       // subnormal
    case 2: return ((uint32_t)(r >> 32) & 0x80FFFFFF) | (0x3E000000u + (uint32_t)((r >> 20) % 0x2000000)); // perto de 1
    case 3: return (uint32_t)(r >> 32) | 0x00800000;                       // grande faixa
    default: {
        uint32_t e = 0x70 + (r >> 40) % 0x20;                              // faixa típica
        return ((uint32_t)(r >> 8) & 0x807FFFFF) | (e << 23);
    }
    }
}

static uint32_t eval(int op, int rm, uint32_t a, uint32_t b, uint32_t c) {
    dut->op = op; dut->rm = rm; dut->a = a; dut->b = b; dut->c = c;
    dut->eval();
    return dut->res;
}

static void check(const char *name, int rm, uint32_t a, uint32_t b, uint32_t c, uint32_t got, uint32_t exp) {
    checks++;
    if (got != exp) {
        if (errors < 20)
            printf("ERRO %s rm=%d a=%08x b=%08x c=%08x: rtl=%08x ref=%08x\n", name, rm, a, b, c, got, exp);
        errors++;
    }
}

static uint32_t canon(float f) { uint32_t u = f2u(f); return isnanu(u) ? 0x7FC00000 : u; }

// referência de FCVT.W[U].S
static uint32_t ref_f2i(uint32_t a, bool sgn, int rm) {
    float f = u2f(a);
    if (std::isnan(f)) return sgn ? 0x7FFFFFFF : 0xFFFFFFFF;
    double r;
    if (rm == 4) r = std::round((double)f);
    else { double d = f; fesetround(host_rm[rm]); BAR(d); r = std::nearbyint(d); BAR(r); fesetround(FE_TONEAREST); }
    if (sgn) {
        if (r >= 2147483648.0) return 0x7FFFFFFF;
        if (r < -2147483648.0) return 0x80000000;
        return (uint32_t)(int32_t)r;
    }
    if (r <= 0) return 0;
    if (r >= 4294967296.0) return 0xFFFFFFFF;
    return (uint32_t)r;
}

// RMM para produto: produto de dois floats é exato em double
static uint32_t ref_mul_rmm(uint32_t a, uint32_t b) {
    double p = (double)u2f(a) * (double)u2f(b);
    if (std::isnan(p)) return 0x7FC00000;
    float t; fesetround(FE_TOWARDZERO); BAR(p); t = (float)p; BAR(t); fesetround(FE_TONEAREST);
    if (std::isinf(p) || (double)t == p) return f2u((float)p);
    float up = std::nextafter(t, p > 0 ? INFINITY : -INFINITY);
    double mid = ((double)t + (double)up) / 2;
    if (std::isinf(up)) { // estouro entre MAX e inf
        double maxf = 3.4028234663852886e38, half_ulp = std::ldexp(1.0, 103);
        return (std::fabs(p) >= maxf + half_ulp) ? f2u(p > 0 ? INFINITY : -INFINITY) : f2u(t);
    }
    return f2u(std::fabs(p) >= std::fabs(mid) ? up : t);
}

static uint32_t ref_class(uint32_t a) {
    float f = u2f(a); bool s = a >> 31;
    if (std::isinf(f)) return s ? 1 : 128;
    if (isnanu(a)) return (a & 0x400000) ? 512 : 256;
    if (f == 0) return s ? 8 : 16;
    if (std::fpclassify(f) == FP_SUBNORMAL) return s ? 4 : 32;
    return s ? 2 : 64;
}

static uint32_t ref_minmax(uint32_t a, uint32_t b, bool mx) {
    if (isnanu(a) && isnanu(b)) return 0x7FC00000;
    if (isnanu(a)) return b;
    if (isnanu(b)) return a;
    float fa = u2f(a), fb = u2f(b);
    if (fa == 0 && fb == 0) return mx ? ((a & b) & 0x80000000) : ((a | b) & 0x80000000);
    return mx ? (fa > fb ? a : b) : (fa < fb ? a : b);
}

static uint32_t run_ds(bool sq, int rm, uint32_t a, uint32_t b) {
    dut->rm = rm; dut->a = a; dut->b = b; dut->ds_sqrt = sq; dut->ds_start = 1;
    dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval();
    dut->ds_start = 0;
    for (int i = 0; i < 100 && !dut->ds_done; i++) { dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); }
    return dut->ds_res;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    long n = argc > 1 ? atol(argv[1]) : 200000;
    dut = new Vfp_unit_top;
    dut->rst_n = 0; dut->clk = 0; dut->eval(); dut->rst_n = 1; dut->eval();

    for (long i = 0; i < n; i++) {
        uint32_t a = rand_fp(), b = rand_fp(), c = rand_fp();
        // casos de cancelamento: c ~ -a*b
        if ((i & 7) == 0) { fesetround(FE_TONEAREST); c = f2u(-(u2f(a) * u2f(b))) ^ (uint32_t)(rng() & 3); }
        int rm = i % 4;
        float fa = u2f(a), fb = u2f(b), fc = u2f(c);
        int64_t i64 = (int64_t)(((uint64_t)b << 32) | a) >> (rng() % 40);
        int32_t ia = (int32_t)a;
        uint32_t ua = a;
        // barreiras: impedem o GCC de mover as operações para fora do modo de arredondamento
        fesetround(host_rm[rm]);
        BAR(fa); BAR(fb); BAR(fc); BAR(i64); BAR(ia); BAR(ua);
        float x_fma = std::fma(fa, fb, fc), x_add = fa + fb, x_mul = fa * fb, x_div = fa / fb;
        float x_sqrt = std::sqrt(fa), x_i2f = (float)ia, x_u2f = (float)ua, x_l2f = (float)i64;
        BAR(x_fma); BAR(x_add); BAR(x_mul); BAR(x_div); BAR(x_sqrt); BAR(x_i2f); BAR(x_u2f); BAR(x_l2f);
        fesetround(FE_TONEAREST);
        uint32_t r_fma = canon(x_fma), r_add = canon(x_add), r_mul = canon(x_mul), r_div = canon(x_div);
        uint32_t r_sqrt = canon(x_sqrt), r_i2f = f2u(x_i2f), r_u2f = f2u(x_u2f), r_l2f = f2u(x_l2f);

        check("fma", rm, a, b, c, eval(0, rm, a, b, c), r_fma);
        check("add", rm, a, b, 0, eval(1, rm, a, b, 0), r_add);
        check("mul", rm, a, b, 0, eval(2, rm, a, b, 0), r_mul);
        check("cvt.s.w", rm, a, 0, 0, eval(3, rm, a, 0, 0), r_i2f);
        check("cvt.s.wu", rm, a, 0, 0, eval(4, rm, a, 0, 0), r_u2f);
        check("cvt.s.l", rm, (uint32_t)i64, (uint32_t)((uint64_t)i64 >> 32), 0,
              eval(11, rm, (uint32_t)i64, (uint32_t)((uint64_t)i64 >> 32), 0), r_l2f);
        int rm5 = i % 5;
        check("cvt.w.s", rm5, a, 0, 0, eval(5, rm5, a, 0, 0), ref_f2i(a, true, rm5));
        check("cvt.wu.s", rm5, a, 0, 0, eval(6, rm5, a, 0, 0), ref_f2i(a, false, rm5));
        uint32_t cmp = ((fa == fb) << 2) | ((fa < fb) << 1) | (fa <= fb);
        check("cmp", 0, a, b, 0, eval(7, 0, a, b, 0), cmp);
        check("min", 0, a, b, 0, eval(8, 0, a, b, 0), ref_minmax(a, b, false));
        check("max", 0, a, b, 0, eval(9, 0, a, b, 0), ref_minmax(a, b, true));
        check("class", 0, a, 0, 0, eval(10, 0, a, 0, 0), ref_class(a));
        check("mul.rmm", 4, a, b, 0, eval(2, 4, a, b, 0), ref_mul_rmm(a, b));
        if ((i & 3) == 0) {
            check("div", rm, a, b, 0, run_ds(false, rm, a, b), r_div);
            check("sqrt", rm, a, 0, 0, run_ds(true, rm, a, 0), r_sqrt);
        }
    }
    printf("fp_unit: %ld verificações, %ld erros\n", checks, errors);
    delete dut;
    return errors ? 1 : 0;
}
