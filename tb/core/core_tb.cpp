// Testbench de um núcleo Krypton isolado: memória ideal com latência aleatória.
//   Vcore_tb_top <elf> [warps] [--tohost N]  -> roda um workgroup de 'warps' warps
#include "Vcore_tb_top.h"
#include "verilated.h"
#include "../common/kr_mem.h"
#include <deque>
#include <random>

#ifndef NW
#define NW 4
#endif
#ifndef NT
#define NT 8
#endif

struct Rsp { uint64_t t; uint8_t data[64]; uint32_t tag; };

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) { fprintf(stderr, "uso: %s prog.elf [warps]\n", argv[0]); return 2; }
    int nwarps = argc > 2 ? atoi(argv[2]) : NW;
    int nthr = argc > 3 ? atoi(argv[3]) : NT;
    const char *dump = argc > 5 ? argv[4] : nullptr;     // arquivo e nº de palavras de kr_out
    unsigned dump_words = argc > 5 ? atoi(argv[5]) : 0;
    uint32_t tmask = nthr >= 32 ? 0xFFFFFFFFu : ((1u << nthr) - 1);
    uint64_t max_cycles = 2000000;

    SparseMem mem;
    ElfInfo elf;
    if (!load_elf32(mem, argv[1], elf)) return 2;
    uint32_t tohost = elf.syms.count("tohost") ? elf.syms["tohost"] : 0;
    for (uint32_t i = 0; i < 256; i++) mem.wr32(tohost + 4 * i, 0);

    auto *d = new Vcore_tb_top;
    std::mt19937 rng(1);
    std::deque<Rsp> q[2];
    uint64_t cyc = 0;

    d->clk = 0; d->rst_n = 0; d->eval();
    d->clk = 1; d->eval(); d->clk = 0; d->rst_n = 1;
    d->cfg_local_base = 0x40000000;
    d->cfg_stack_log2 = 10;
    d->inval_req = 0;

    int launched = 0;
    bool done = false;
    while (cyc < max_cycles && !done) {
        // entradas do ciclo
        d->launch_valid = 0;
        if (launched < nwarps) {
            d->launch_valid = 1;
            d->launch_wid = launched;
            d->launch_pc = elf.entry;
            d->launch_mask = tmask;
            d->launch_args = 0;
            d->launch_group = 0;
            d->launch_gbase = launched * NT;
            d->launch_lbase = launched * NT;
            d->launch_gsize = nwarps * NT;
            d->launch_bar_id = 0;
            d->launch_bar_cnt = nwarps;
            launched++;
        }
        uint32_t rv = 0, rr = 0;
        for (int p = 0; p < 2; p++) {
            if (rng() % 8) rr |= 1u << p;
            if (!q[p].empty() && q[p].front().t <= cyc) {
                rv |= 1u << p;
                for (int w = 0; w < 16; w++) {
                    uint32_t v; memcpy(&v, q[p].front().data + 4 * w, 4);
                    d->r_data[p * 16 + w] = v;
                }
                uint32_t t = d->r_tag;
                t = (t & ~(0xFFFu << (12 * p))) | (q[p].front().tag << (12 * p));
                d->r_tag = t;
            }
        }
        d->r_valid = rv;
        d->m_ready = rr;
        d->clk = 0; d->eval();

        for (int p = 0; p < 2; p++) {
            if (((d->m_valid >> p) & 1) && ((rr >> p) & 1)) {
                Rsp r{};
                uint32_t addr = (uint32_t)(d->m_addr >> (32 * p));
                r.tag = (d->m_tag >> (12 * p)) & 0xFFF;
                r.t = cyc + 2 + rng() % 20;
                if (!q[p].empty() && r.t < q[p].back().t) r.t = q[p].back().t;
                bool we = (d->m_we >> p) & 1, amo = (d->m_amo >> p) & 1;
                if (amo) {
                    uint32_t old = mem.amo(addr, (d->m_amo_op >> (4 * p)) & 15, d->m_wdata[p * 16], d->m_wdata[p * 16 + 1] & 0xFFFF);
                    memcpy(r.data, &old, 4);
                } else if (we) {
                    uint8_t buf[64];
                    for (int w = 0; w < 16; w++) memcpy(buf + 4 * w, &d->m_wdata[p * 16 + w], 4);
                    uint64_t mask = d->m_wmask[p * 2] | ((uint64_t)d->m_wmask[p * 2 + 1] << 32);
                    mem.write_line(addr, buf, mask);
                } else {
                    mem.read_line(addr, r.data);
                }
                q[p].push_back(r);
            }
            if ((rv >> p) & 1) q[p].pop_front();
        }
        d->clk = 1; d->eval();
        cyc++;
        if (launched == nwarps && d->idle && q[0].empty() && q[1].empty() && cyc > 10) done = true;
    }

    int fails = 0;
    if (!done) { printf("TIMEOUT após %lu ciclos\n", (unsigned long)cyc); fails++; }
    if (d->err_valid) { printf("ERRO: instrução ilegal %08x em pc=%08x\n", d->err_instr, d->err_pc); fails++; }
    if (dump) {
        FILE *f = fopen(dump, "wb");
        uint32_t base = elf.syms["kr_out"];
        for (unsigned i = 0; i < dump_words; i++) { uint32_t v = mem.rd32(base + 4 * i); fwrite(&v, 4, 1, f); }
        fclose(f);
    }
    for (int t = 0; tohost && t < nwarps * NT; t++) {
        if (!((tmask >> (t % NT)) & 1)) continue;
        uint32_t v = mem.rd32(tohost + 4 * t);
        if (v != 1) {
            if (fails < 8) printf("thread %d: tohost=%u (teste %u)\n", t, v, v >> 1);
            fails++;
        }
    }
    printf("%s: %s  ciclos=%lu instr=%u\n", argv[1], fails ? "FALHOU" : "OK", (unsigned long)cyc, d->perf_instrs);
    delete d;
    return fails ? 1 : 0;
}
