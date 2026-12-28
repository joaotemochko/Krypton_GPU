// Simulação da GPU Krypton completa (Verilator) + modelo da CPU/driver e da memória do SoC.
#pragma once
#include "Vkrypton_gpu.h"
#include "verilated.h"
#ifdef KR_SAIF
#include "verilated_saif_c.h"
#endif
#include "../common/kr_mem.h"
#include "axi_slave.h"
#include "krypton_hw.h"
#include <cstdio>
#include <ctime>
#include <functional>
#include <unordered_map>
#include <algorithm>
#include <string>

#ifndef AXI_DW
#define AXI_DW 128
#endif

static const uint64_t DRAM_BASE = 0x80000000ull;   // memória física do Alchemist SoC

struct GpuSim {
    Vkrypton_gpu *d;
    SparseMem mem;
    AxiSlave<AXI_DW / 8> axi;
    uint64_t cyc = 0;
#ifdef KR_SAIF
    VerilatedSaifC saif;
    uint64_t saif0 = 1000, saif1 = 11000;
#endif
    // CPU -> AXI-Lite
    int lw_state = 0; uint32_t lw_addr = 0, lw_data = 0;
    // driver
    uint32_t rb_va = 0x00100000, rb_size = 0x4000, wptr = 0;
    uint32_t heap = 0x02000000;
    uint32_t fence_seq = 0, fence_va = 0;
    bool verbose = false;
    uint32_t max_group = 0;   // NW*NT
    // GMMU (tabelas Sv39 montadas pelo "driver")
    bool mmu = false;
    std::unordered_map<uint32_t, uint64_t> pmap;   // página virtual -> endereço físico da página
    uint64_t pt_root = 0, pt_next = 0;

    GpuSim() : axi(mem) {
        d = new Vkrypton_gpu;
        d->clk = 0; d->rst_n = 0;
#ifdef KR_SAIF
        // atividade para a estimativa de consumo: KR_SAIF_WIN=início,fim (ciclos)
        if (getenv("KR_SAIF_WIN")) sscanf(getenv("KR_SAIF_WIN"), "%lu,%lu", &saif0, &saif1);
        Verilated::traceEverOn(true);
        d->trace(&saif, 99);
#endif
        idle_inputs();
        d->eval();
        for (int i = 0; i < 4; i++) tick();
        d->rst_n = 1;
        tick();
    }
    ~GpuSim() { d->final(); delete d; }

    void idle_inputs() {
        d->s_axil_awvalid = 0; d->s_axil_wvalid = 0; d->s_axil_bready = 1;
        d->s_axil_arvalid = 0; d->s_axil_rready = 1; d->s_axil_wstrb = 0xF;
    }

    // ------------------------------------------------------------------
    // Um ciclo de clock com o modelo AXI
    // ------------------------------------------------------------------
    void tick() {
#ifdef KR_SAIF
        if (cyc == saif0) saif.open(getenv("KR_SAIF_FILE") ? getenv("KR_SAIF_FILE") : "krypton.saif");
        if (cyc == saif1) { saif.close(); fprintf(stderr, "SAIF: ciclos %lu a %lu\n", saif0, saif1); }
        const bool st = cyc >= saif0 && cyc < saif1;
        #define KR_SAIF_DUMP(t) if (st) saif.dump(t)
#else
        #define KR_SAIF_DUMP(t)
#endif
        const int BEAT = AXI_DW / 8;
        // entradas do escravo AXI
        d->m_axi_arready = axi.coin(axi.ready_pct);
        d->m_axi_awready = axi.coin(axi.ready_pct);
        d->m_axi_wready  = axi.coin(axi.ready_pct);
        // escolhe a transação de leitura a responder (pode trocar entre IDs a cada batida)
        if (axi.cur < 0 || (axi.interleave && axi.coin(30))) {
            int p = axi.pick_rd(cyc);
            if (p >= 0) axi.cur = p;
        }
        d->m_axi_rvalid = 0;
        if (axi.cur >= 0 && axi.rd[axi.cur].t <= cyc) {
            auto &r = axi.rd[axi.cur];
            d->m_axi_rvalid = 1;
            d->m_axi_rid = r.id;
            d->m_axi_rresp = 0;
            d->m_axi_rlast = (r.beat == r.beats - 1);
            uint8_t buf[BEAT];
            mem.read(r.addr + (uint64_t)r.beat * BEAT, buf, BEAT);
            for (int w = 0; w < BEAT / 4; w++) { uint32_t v; memcpy(&v, buf + 4 * w, 4); d->m_axi_rdata[w] = v; }
        }
        d->m_axi_bvalid = 0;
        if (!axi.bq.empty() && axi.bq.front().t <= cyc) {
            d->m_axi_bvalid = 1; d->m_axi_bid = axi.bq.front().id; d->m_axi_bresp = 0;
        }
        // AXI-Lite (CPU)
        d->clk = 0;
        d->eval();
        KR_SAIF_DUMP((cyc - saif0) * 10);

        // handshakes amostrados antes da borda
        bool ar = d->m_axi_arvalid && d->m_axi_arready;
        bool aw = d->m_axi_awvalid && d->m_axi_awready;
        bool w  = d->m_axi_wvalid && d->m_axi_wready;
        bool r  = d->m_axi_rvalid && d->m_axi_rready;
        bool b  = d->m_axi_bvalid && d->m_axi_bready;
        uint32_t arid = d->m_axi_arid, awid = d->m_axi_awid;
        uint64_t araddr = d->m_axi_araddr, awaddr = d->m_axi_awaddr;
        int arlen = d->m_axi_arlen, awlen = d->m_axi_awlen;
        uint8_t wdata[BEAT]; uint64_t wstrb = 0; bool wlast = d->m_axi_wlast;
        if (w) {
            for (int k = 0; k < BEAT / 4; k++) { uint32_t v = d->m_axi_wdata[k]; memcpy(wdata + 4 * k, &v, 4); }
            wstrb = (uint64_t)d->m_axi_wstrb;
        }
        bool lw_aw = d->s_axil_awvalid && d->s_axil_awready;
        bool lw_w  = d->s_axil_wvalid && d->s_axil_wready;

        d->clk = 1;
        d->eval();
        KR_SAIF_DUMP((cyc - saif0) * 10 + 5);
        cyc++;
        static const uint64_t max_cyc = getenv("KR_MAX_CYCLES") ? strtoull(getenv("KR_MAX_CYCLES"), 0, 0) : 0;
        if (max_cyc && cyc >= max_cyc) { fprintf(stderr, "KR_MAX_CYCLES atingido\n"); exit(0); }
        static const double max_sec = getenv("KR_MAX_SECONDS") ? atof(getenv("KR_MAX_SECONDS")) : 0;
        if (max_sec > 0 && (cyc & 1023) == 0 && (double)clock() / CLOCKS_PER_SEC > max_sec) {
            fprintf(stderr, "KR_MAX_SECONDS atingido em %lu ciclos\n", (unsigned long)cyc); exit(0);
        }

        // atualiza o modelo
        if (ar) {
            if (araddr < DRAM_BASE) fprintf(stderr, "[%lu] AXI leitura fora da DRAM: %lx\n", (unsigned long)cyc, (unsigned long)araddr);
            axi.rd.push_back({arid, araddr, arlen + 1, 0, cyc + axi.lat()});
            axi.rd_bytes += (uint64_t)(arlen + 1) * BEAT;
        }
        if (r) {
            auto &rr = axi.rd[axi.cur];
            rr.beat++;
            if (rr.beat == rr.beats) { axi.rd.erase(axi.rd.begin() + axi.cur); axi.cur = -1; }
        }
        if (aw) axi.aw.push_back({awid, awaddr, awlen + 1});
        if (w) {
            typename decltype(axi)::Wb wb;
            memcpy(wb.d, wdata, BEAT); wb.strb = wstrb; wb.last = wlast;
            axi.wq.push_back(wb);
        }
        // aplica bursts completos (W pode chegar antes do AW)
        while (!axi.aw.empty()) {
            size_t k = 0;
            while (k < axi.wq.size() && !axi.wq[k].last) k++;
            if (k == axi.wq.size()) break;
            auto a = axi.aw.front();
            if ((int)k + 1 != a.beats) fprintf(stderr, "WLAST com batidas erradas (%zu/%d)\n", k + 1, a.beats);
            for (size_t bt = 0; bt <= k; bt++) {
                for (int j = 0; j < BEAT; j++)
                    if ((axi.wq[bt].strb >> j) & 1) mem.wr8(a.addr + bt * BEAT + j, axi.wq[bt].d[j]);
                axi.wr_bytes += BEAT;
            }
            axi.wq.erase(axi.wq.begin(), axi.wq.begin() + k + 1);
            axi.bq.push_back({a.id, cyc + axi.lat() / 2});
            axi.aw.pop_front();
        }
        if (b) axi.bq.pop_front();
        if (lw_aw) d->s_axil_awvalid = 0;
        if (lw_w) d->s_axil_wvalid = 0;
    }

    // ------------------------------------------------------------------
    // Acesso aos registradores (CPU via AXI4-Lite)
    // ------------------------------------------------------------------
    void reg_wr(uint32_t a, uint32_t v) {
        d->s_axil_awaddr = a; d->s_axil_awvalid = 1;
        d->s_axil_wdata = v; d->s_axil_wvalid = 1;
        int guard = 0;
        while ((d->s_axil_awvalid || d->s_axil_wvalid) && guard++ < 1000) tick();
        while (!d->s_axil_bvalid && guard++ < 1000) tick();
        tick();
    }
    uint32_t reg_rd(uint32_t a) {
        d->s_axil_araddr = a; d->s_axil_arvalid = 1;
        d->clk = 0; d->eval();
        int guard = 0;
        while (!d->s_axil_arready && guard++ < 1000) tick();
        tick();
        d->s_axil_arvalid = 0;
        while (!d->s_axil_rvalid && guard++ < 1000) tick();
        uint32_t v = d->s_axil_rdata;
        tick();
        return v;
    }

    // ------------------------------------------------------------------
    // Driver
    // ------------------------------------------------------------------
    uint64_t pa(uint32_t va) {
        if (!mmu) return DRAM_BASE + va;
        auto it = pmap.find(va >> 12);
        if (it == pmap.end()) { fprintf(stderr, "VA %08x não mapeado\n", va); exit(3); }
        return it->second + (va & 4095);
    }
    uint32_t alloc(uint32_t bytes, uint32_t align = 64) {
        heap = (heap + align - 1) & ~(align - 1);
        uint32_t r = heap; heap += bytes; return r;
    }
    void wr32(uint32_t va, uint32_t v) { mem.wr32(pa(va), v); }
    uint32_t rd32(uint32_t va) { return mem.rd32(pa(va)); }
    void wrf(uint32_t va, float f) { mem.wrf(pa(va), f); }
    float rdf(uint32_t va) { return mem.rdf(pa(va)); }
    void write(uint32_t va, const void *p, size_t n) {
        for (size_t i = 0; i < n;) {
            size_t k = std::min<size_t>(n - i, 4096 - ((va + i) & 4095));
            mem.write(pa(va + i), (const uint8_t *)p + i, k); i += k;
        }
    }
    void read(uint32_t va, void *p, size_t n) {
        for (size_t i = 0; i < n;) {
            size_t k = std::min<size_t>(n - i, 4096 - ((va + i) & 4095));
            mem.read(pa(va + i), (uint8_t *)p + i, k); i += k;
        }
    }
    // ---- tabelas Sv39 ----
    uint64_t pt_alloc() { uint64_t a = pt_next; pt_next += 4096; for (int i = 0; i < 512; i++) mem.wr32(a + 8 * i, 0), mem.wr32(a + 8 * i + 4, 0); return a; }
    void pte_wr(uint64_t a, uint64_t v) { mem.wr32(a, (uint32_t)v); mem.wr32(a + 4, (uint32_t)(v >> 32)); }
    uint64_t pte_rd(uint64_t a) { return mem.rd32(a) | ((uint64_t)mem.rd32(a + 4) << 32); }
    static const uint64_t PTE_V = 1, PTE_R = 2, PTE_W = 4, PTE_X = 8, PTE_A = 64, PTE_D = 128;
    // mapeia uma página (lvl 0 = 4 KB, 1 = 2 MB) com permissões RW(X)
    void map(uint32_t va, uint64_t phys, int lvl = 0, uint64_t perm = PTE_R | PTE_W | PTE_X) {
        if (!pt_root) { pt_next = DRAM_BASE + 0x08000000; pt_root = pt_alloc(); }
        uint64_t t = pt_root;
        for (int l = 2; l > lvl; l--) {
            uint64_t vpn = (l == 2) ? (va >> 30) & 3 : (va >> 21) & 511;
            uint64_t e = pte_rd(t + 8 * vpn);
            if (!(e & PTE_V)) { uint64_t n = pt_alloc(); e = ((n >> 12) << 10) | PTE_V; pte_wr(t + 8 * vpn, e); }
            t = (e >> 10) << 12;
        }
        uint64_t vpn = (lvl == 1) ? (va >> 21) & 511 : (va >> 12) & 511;
        pte_wr(t + 8 * vpn, ((phys >> 12) << 10) | perm | PTE_V | PTE_A | PTE_D);
        uint32_t sz = lvl == 1 ? (1u << 21) : 4096;
        for (uint32_t o = 0; o < sz; o += 4096) pmap[(va + o) >> 12] = phys + o;
    }
    void mmu_enable() {
        reg_wr(KR_REG_MMU_ROOT_LO, (uint32_t)pt_root);
        reg_wr(KR_REG_MMU_ROOT_HI, (uint32_t)(pt_root >> 32));
        reg_wr(KR_REG_MMU_CTRL, 1);
        mmu = true;
    }

    void init(uint32_t stack_log2 = 10) {
        if (reg_rd(KR_REG_ID) != 0x4B525931) { fprintf(stderr, "ID da GPU inválido\n"); exit(2); }
        reg_wr(KR_REG_MEM_BASE_LO, (uint32_t)DRAM_BASE);
        reg_wr(KR_REG_MEM_BASE_HI, (uint32_t)(DRAM_BASE >> 32));
        reg_wr(KR_REG_RB_BASE, rb_va);
        reg_wr(KR_REG_RB_SIZE, rb_size);
        reg_wr(KR_REG_LOCAL_BASE, 0x0F000000);
        reg_wr(KR_REG_STACK_LOG2, stack_log2);
        reg_wr(KR_REG_IRQ_ENABLE, 7);
        fence_va = alloc(64);
        uint32_t cfg = reg_rd(KR_REG_CONFIG);
        max_group = ((cfg >> 8) & 0xFF) * ((cfg >> 16) & 0xFF);
        wptr = 0;
    }

    void submit(const kr_cmd_t &c) {
        if (getenv("KR_PROGRESS")) fprintf(stderr, "[%lu] cmd %02x\n", (unsigned long)cyc, c.w[0] & 0xFF);
        write(rb_va + wptr, &c, 32);
        wptr = (wptr + 32) & (rb_size - 1);
        reg_wr(KR_REG_RB_WPTR, wptr);
    }
    void dispatch(uint32_t pc, uint32_t args, uint32_t groups, uint32_t gsize, bool async = false) {
        kr_cmd_t c{}; c.w[0] = KR_CMD_DISPATCH | (async ? KR_DISPATCH_ASYNC : 0); c.w[1] = pc; c.w[2] = args; c.w[3] = groups; c.w[4] = gsize;
        submit(c);
    }
    void draw(uint32_t tris, uint32_t ntris, uint32_t rt, uint32_t fs_pc, uint32_t fs_args,
              uint32_t pool, uint32_t pool_size) {
        kr_cmd_t c{}; c.w[0] = KR_CMD_DRAW; c.w[1] = tris; c.w[2] = ntris; c.w[3] = rt; c.w[4] = fs_pc;
        c.w[5] = fs_args; c.w[6] = pool; c.w[7] = pool_size;
        submit(c);
    }
    uint32_t fence(bool irq = true) {
        kr_cmd_t c{}; c.w[0] = KR_CMD_FENCE | (irq ? KR_FENCE_IRQ : 0); c.w[1] = fence_va; c.w[2] = ++fence_seq;
        submit(c);
        return fence_seq;
    }
    // espera o fence pela IRQ (como o driver faria); devolve false em timeout/erro
    bool wait_fence(uint32_t seq, uint64_t max_cycles = 20000000) {
        uint64_t start = cyc, last = cyc;
        static const bool prog = getenv("KR_PROGRESS") != nullptr;
        while (cyc - start < max_cycles) {
            for (int i = 0; i < 256; i++) tick();
            if (prog && cyc - last >= 100000) {
                last = cyc;
                fprintf(stderr, "[%lu] rptr=%u/%u status=%x instr=%u tris=%u bins=%u quads=%u pix=%u l2miss=%u\n",
                        (unsigned long)cyc, reg_rd(KR_REG_RB_RPTR), wptr, reg_rd(KR_REG_STATUS),
                        perf(KR_PERF_INSTRS), perf(KR_PERF_TRIS), perf(KR_PERF_BINS), perf(KR_PERF_QUADS),
                        perf(KR_PERF_PIXELS), perf(KR_PERF_L2_MISS));
            }
            if (d->irq) {
                uint32_t st = reg_rd(KR_REG_IRQ_STATUS);
                reg_wr(KR_REG_IRQ_STATUS, st);
                if (st & 6) { report_error(); return false; }
                if ((st & 1) && rd32(fence_va) == seq && reg_rd(KR_REG_FENCE_VALUE) == seq) return true;
            }
        }
        fprintf(stderr, "TIMEOUT esperando fence %u (rptr=%u wptr=%u status=%x)\n", seq,
                reg_rd(KR_REG_RB_RPTR), wptr, reg_rd(KR_REG_STATUS));
        return false;
    }
    void report_error() {
        uint32_t st = reg_rd(KR_REG_STATUS);
        fprintf(stderr, "GPU erro: status=%x pc=%08x instr=%08x onde=%x mmu_va=%08x causa=%u\n", st,
                reg_rd(KR_REG_ERR_PC), reg_rd(KR_REG_ERR_INSTR), reg_rd(KR_REG_ERR_WHERE),
                reg_rd(KR_REG_MMU_FAULT_VA), reg_rd(KR_REG_MMU_FAULT_CAUSE));
    }
    uint32_t perf(int n) { return reg_rd(KR_REG_PERF(n)); }

    ElfInfo load_kernel(const std::string &path) {
        ElfInfo e;
        SparseMem tmp;
        if (!load_elf32(tmp, path.c_str(), e, 0)) exit(2);
        for (auto &pg : tmp.pages) write((uint32_t)(pg.first << 12), pg.second.data(), 4096);
        if (e.end > heap - 0x100000 && e.end < 0x0F000000) heap = (e.end + 0xFFFF) & ~0xFFFFu;
        return e;
    }
};
