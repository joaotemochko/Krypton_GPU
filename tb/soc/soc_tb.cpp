// Co-simulação do Alchemist RV SoC: cluster RV64 (Nebula ou Supernova) + GPU Krypton.
//   - RAM, UART, CLINT e finisher: modelo de SoC do repositório da CPU (soc_model.h);
//   - janela 0x1100_0000..+4K: registradores da GPU (convertido para AXI4-Lite);
//   - mestre AXI4 da GPU acessa a mesma RAM;
//   - IRQ da GPU -> interrupção externa de máquina do hart 0.
//
//   Valchemist_soc_top programa_cpu.elf --gpu=kernel.elf ... [--dump=arquivo]
//   --dump grava a memória da GPU (VA 0x01000000, 48 MB) no fim, para `Vkrypton_gpu memcheck`
#include "Valchemist_soc_top.h"
#include "verilated.h"
#include "soc_model.h"
#include <deque>
#include <random>

static uint64_t g_cycle = 0;
double sc_time_stamp() { return (double)g_cycle; }

static const uint64_t GPU_MMIO = 0x11000000, GPU_MMIO_SZ = 0x1000;
static const uint64_t GPU_SHM  = 0x88000000;    // KR_SHM_BASE
static const int GDW = 16;                      // bytes por batida do AXI da GPU

struct Burst { uint64_t addr; int len, size, beat; uint32_t id; uint64_t t; };

// carrega um ELF32 de kernel da GPU na RAM: PA = GPU_SHM + VA
static bool load_gpu_elf(const char *path, Soc &soc) {
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "não abriu %s\n", path); return false; }
    std::vector<uint8_t> b;
    fseek(f, 0, SEEK_END); b.resize(ftell(f)); fseek(f, 0, SEEK_SET);
    if (fread(b.data(), 1, b.size(), f) != b.size()) { fclose(f); return false; }
    fclose(f);
    auto u16 = [&](size_t o) { uint16_t v; memcpy(&v, &b[o], 2); return v; };
    auto u32 = [&](size_t o) { uint32_t v; memcpy(&v, &b[o], 4); return v; };
    for (int i = 0; i < u16(44); i++) {
        size_t ph = u32(28) + i * 32;
        if (u32(ph) != 1) continue;
        uint32_t off = u32(ph + 4), va = u32(ph + 8), fsz = u32(ph + 16), msz = u32(ph + 20);
        uint8_t *p = soc.ptr(GPU_SHM + va);
        if (!p) { fprintf(stderr, "kernel fora da RAM\n"); return false; }
        for (uint32_t k = 0; k < msz; k++) p[k] = k < fsz ? b[off + k] : 0;
    }
    return true;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    std::string elf, dump;
    std::vector<std::string> gpu_elfs;
    uint64_t max_cycles = 50000000;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a.rfind("--gpu=", 0) == 0) gpu_elfs.push_back(a.substr(6));
        else if (a.rfind("--dump=", 0) == 0) dump = a.substr(7);
        else if (a.rfind("--max-cycles=", 0) == 0) max_cycles = strtoull(a.c_str() + 13, 0, 0);
        else if (a[0] != '+' && a[0] != '-') elf = a;
    }
    Soc soc(256);
    ElfInfo info;
    if (elf.empty() || !load_elf(elf.c_str(), soc, info)) { fprintf(stderr, "uso: %s prog.elf --gpu=k.elf\n", argv[0]); return 2; }
    for (auto &g : gpu_elfs) if (!load_gpu_elf(g.c_str(), soc)) return 2;

    auto *t = new Valchemist_soc_top;
    std::mt19937 rng(5);
    auto stall = [&](int p) { return (int)(rng() % 100) < p; };

    t->clk = 0; t->rst_n = 0; t->i_reset_vector = info.entry ? info.entry : 0x80000000ull;
    for (int i = 0; i < 6; i++) { t->clk = 0; t->eval(); t->clk = 1; t->eval(); }
    t->clk = 0; t->eval(); t->rst_n = 1;

    // ---- estado do escravo da CPU (64 bits, ID 0, em ordem) ----
    std::deque<Burst> rq, wq;
    std::deque<bool> berr;
    int bpend = 0;
    bool r_valid = false, b_valid = false, r_last = false;
    uint64_t r_data = 0; int r_resp = 0, b_resp = 0;
    // MMIO da GPU via AXI4-Lite
    enum { L_IDLE, L_RD, L_WR } lst = L_IDLE;
    bool lr_done = false; uint64_t lr_data = 0;
    std::deque<std::pair<uint64_t, uint32_t>> lw_q;   // escritas pendentes (endereço, dado)
    int lw_inflight = 0;
    // ---- escravo do mestre AXI da GPU ----
    std::vector<Burst> grq;
    std::deque<Burst> gaw;
    std::deque<std::pair<std::vector<uint8_t>, uint64_t>> gw;  // batidas W (dado, strobe)
    std::deque<Burst> gb;
    int gcur = -1;

    for (g_cycle = 0; g_cycle < max_cycles; g_cycle++) {
        if (g_cycle % 100 == 0 && g_cycle) soc.mtime++;
        t->i_timer_irq = soc.mtime >= soc.mtimecmp[0];
        t->i_software_irq = soc.msip[0] & 1;
        t->i_external_irq = soc.plic_irq(0) | t->irq;
        t->i_s_external_irq = soc.plic_irq(1);

        // =========== CPU: prepara R ===========
        if (!r_valid && !rq.empty()) {
            Burst &b = rq.front();
            uint64_t a = b.addr + (uint64_t)b.beat * (1ull << b.size), aw = a & ~7ull;
            if (a >= GPU_MMIO && a < GPU_MMIO + GPU_MMIO_SZ) {
                if (lst == L_IDLE && lw_q.empty() && lw_inflight == 0 && !lr_done) {
                    t->s_axil_araddr = a & 0xFFC; t->s_axil_arvalid = 1; lst = L_RD;
                }
                if (lr_done) {
                    r_valid = true; r_data = (a & 4) ? (lr_data << 32) : lr_data;
                    r_last = (b.beat == b.len); r_resp = 0; lr_done = false;
                }
            } else if (!stall(20)) {
                bool ok = true; uint64_t v = 0;
                if (b.size < 3 || !soc.in_ram(aw, 8)) ok = soc.uncached_read(aw, (uint8_t)(((1u << (1u << b.size)) - 1) << (a & 7)), v);
                else memcpy(&v, soc.ptr(aw), 8);
                r_valid = true; r_data = v; r_last = (b.beat == b.len); r_resp = ok ? 0 : 2;
            }
        }
        if (!b_valid && bpend > 0 && !stall(20)) { b_valid = true; b_resp = berr.front() ? 2 : 0; }
        // AXI4-Lite: próxima escrita pendente
        if (lst == L_IDLE && !lw_q.empty()) {
            t->s_axil_awaddr = lw_q.front().first & 0xFFC; t->s_axil_awvalid = 1;
            t->s_axil_wdata = lw_q.front().second; t->s_axil_wvalid = 1; t->s_axil_wstrb = 0xF;
            lw_q.pop_front(); lst = L_WR;
        }
        t->s_axil_bready = 1; t->s_axil_rready = 1;
        t->i_m_axi_rvalid = r_valid; t->i_m_axi_rdata = r_data; t->i_m_axi_rlast = r_last;
        t->i_m_axi_rresp = r_resp; t->i_m_axi_rid = 0;
        t->i_m_axi_bvalid = b_valid; t->i_m_axi_bresp = b_resp; t->i_m_axi_bid = 0;
        bool arready = !stall(20), awready = !stall(20), wready = !stall(20);
        t->i_m_axi_arready = arready; t->i_m_axi_awready = awready; t->i_m_axi_wready = wready;

        // =========== GPU: escravo de memória ===========
        if (gcur < 0 || stall(30)) {
            std::vector<int> cand;
            for (size_t i = 0; i < grq.size(); i++) {
                bool older = false;
                for (size_t j = 0; j < i; j++) if (grq[j].id == grq[i].id) older = true;
                if (!older && grq[i].t <= g_cycle) cand.push_back((int)i);
            }
            if (!cand.empty()) gcur = cand[rng() % cand.size()];
        }
        t->m_axi_rvalid = 0;
        if (gcur >= 0 && grq[gcur].t <= g_cycle) {
            Burst &b = grq[gcur];
            uint8_t *p = soc.ptr(b.addr + (uint64_t)b.beat * GDW);
            for (int w = 0; w < GDW / 4; w++) { uint32_t v = 0; if (p) memcpy(&v, p + 4 * w, 4); t->m_axi_rdata[w] = v; }
            t->m_axi_rvalid = 1; t->m_axi_rid = b.id; t->m_axi_rlast = (b.beat == b.len); t->m_axi_rresp = p ? 0 : 2;
        }
        t->m_axi_bvalid = 0;
        if (!gb.empty() && gb.front().t <= g_cycle) { t->m_axi_bvalid = 1; t->m_axi_bid = gb.front().id; t->m_axi_bresp = 0; }
        t->m_axi_arready = !stall(15); t->m_axi_awready = !stall(15); t->m_axi_wready = !stall(15);

        t->clk = 0; t->eval();

        // =========== handshakes ===========
        if (t->o_m_axi_arvalid && arready) rq.push_back({t->o_m_axi_araddr, t->o_m_axi_arlen, t->o_m_axi_arsize, 0, 0, 0});
        if (r_valid && t->o_m_axi_rready) { Burst &b = rq.front(); r_valid = false; if (b.beat == b.len) rq.pop_front(); else b.beat++; }
        if (t->o_m_axi_awvalid && awready) wq.push_back({t->o_m_axi_awaddr, t->o_m_axi_awlen, t->o_m_axi_awsize, 0, 0, 0});
        if (t->o_m_axi_wvalid && wready && !wq.empty()) {
            Burst &b = wq.front();
            uint64_t a = (b.addr & ~((1ull << b.size) - 1)) + (uint64_t)b.beat * (1ull << b.size), aw = a & ~7ull;
            uint8_t be = t->o_m_axi_wstrb; uint64_t data = t->o_m_axi_wdata;
            bool ok = true;
            bool last = t->o_m_axi_wlast;
            if (aw >= GPU_MMIO && aw < GPU_MMIO + GPU_MMIO_SZ) {
                if (getenv("SOC_MMIO")) fprintf(stderr, "[%lu] CPU -> GPU reg %03lx = %08x/%08x be=%02x\n", (unsigned long)g_cycle,
                                                (unsigned long)(aw & 0xFFF), (uint32_t)data, (uint32_t)(data >> 32), be);
                if (be & 0x0F) lw_q.push_back({aw, (uint32_t)data});
                if (be & 0xF0) lw_q.push_back({aw + 4, (uint32_t)(data >> 32)});
                lw_inflight++;   // B só depois da escrita na GPU
                if (last) { wq.pop_front(); } else b.beat++;
                berr.push_back(false);
            } else {
                if (be) ok = soc.uncached_write(aw, data, be);
                if (b.beat == 0) berr.push_back(!ok); else if (!ok) berr.back() = true;
                if (last) { wq.pop_front(); bpend++; } else b.beat++;
            }
        }
        if (b_valid && t->o_m_axi_bready) { b_valid = false; bpend--; berr.pop_front(); }
        // AXI4-Lite
        bool l_ar = t->s_axil_arvalid && t->s_axil_arready;
        bool l_r  = t->s_axil_rvalid;
        bool l_aw = t->s_axil_awvalid && t->s_axil_awready;
        bool l_w  = t->s_axil_wvalid && t->s_axil_wready;
        bool l_b  = t->s_axil_bvalid;
        uint32_t l_rdata = t->s_axil_rdata;
        // GPU mestre
        bool g_ar = t->m_axi_arvalid && t->m_axi_arready;
        bool g_r  = t->m_axi_rvalid && t->m_axi_rready;
        bool g_aw = t->m_axi_awvalid && t->m_axi_awready;
        bool g_w  = t->m_axi_wvalid && t->m_axi_wready;
        bool g_b  = t->m_axi_bvalid && t->m_axi_bready;
        Burst nar{t->m_axi_araddr, t->m_axi_arlen, 4, 0, (uint32_t)t->m_axi_arid, g_cycle + 10 + rng() % 40};
        Burst naw{t->m_axi_awaddr, t->m_axi_awlen, 4, 0, (uint32_t)t->m_axi_awid, 0};
        std::vector<uint8_t> wd(GDW);
        for (int w = 0; w < GDW / 4; w++) { uint32_t v = t->m_axi_wdata[w]; memcpy(&wd[4 * w], &v, 4); }
        uint64_t ws = t->m_axi_wstrb; bool wl = t->m_axi_wlast;

        t->clk = 1; t->eval();

        if (l_ar) t->s_axil_arvalid = 0;
        if (l_r && lst == L_RD) { lr_data = l_rdata; lr_done = true; lst = L_IDLE; }
        if (l_aw) t->s_axil_awvalid = 0;
        if (l_w) t->s_axil_wvalid = 0;
        if (l_b && lst == L_WR) {
            lst = L_IDLE;
            if (lw_q.empty() && lw_inflight > 0) { lw_inflight--; bpend++; }
        }
        if (g_ar) {
            grq.push_back(nar);
            static int nlog = 0;
            if (getenv("SOC_GAXI") && nlog++ < 40) fprintf(stderr, "[%lu] GPU AR %lx id=%u\n", (unsigned long)g_cycle, (unsigned long)nar.addr, nar.id);
        }
        if (g_r) { Burst &b = grq[gcur]; if (++b.beat > b.len) { grq.erase(grq.begin() + gcur); gcur = -1; } }
        if (g_aw) gaw.push_back(naw);
        if (g_w) gw.push_back({wd, (ws << 1) | (wl ? 1 : 0)});
        while (!gaw.empty()) {
            size_t k = 0;
            while (k < gw.size() && !(gw[k].second & 1)) k++;
            if (k == gw.size()) break;
            Burst a = gaw.front(); gaw.pop_front();
            for (size_t bt = 0; bt <= k; bt++) {
                uint8_t *p = soc.ptr(a.addr + bt * GDW);
                uint64_t s = gw[bt].second >> 1;
                for (int j = 0; j < GDW && p; j++) if ((s >> j) & 1) p[j] = gw[bt].first[j];
            }
            gw.erase(gw.begin(), gw.begin() + k + 1);
            a.t = g_cycle + 5 + rng() % 20;
            gb.push_back(a);
        }
        if (g_b) gb.pop_front();

        if (soc.finished) break;
    }
    if (!dump.empty()) {
        FILE *f = fopen(dump.c_str(), "wb");
        if (!f || fwrite(soc.ptr(GPU_SHM + 0x01000000), 1, 48u << 20, f) != 48u << 20) { fprintf(stderr, "falha ao gravar %s\n", dump.c_str()); return 6; }
        fclose(f);
    }
    int ret = soc.finished ? soc.exit_code : 5;
    if (!soc.finished) fprintf(stderr, "[soc] limite de ciclos\n");
    fprintf(stderr, "[soc] ciclos=%lu resultado=%s\n", (unsigned long)g_cycle, ret == 0 ? "PASS" : "FAIL");
    t->final();
    delete t;
    return ret;
}
