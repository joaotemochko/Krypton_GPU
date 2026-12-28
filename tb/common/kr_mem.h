// Memória esparsa e carregador ELF32 usados pelos testbenches da Krypton.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>
#include <vector>

struct SparseMem {
    std::unordered_map<uint64_t, std::vector<uint8_t>> pages;   // páginas de 4 KB
    uint8_t *page(uint64_t a) {
        auto &p = pages[a >> 12];
        if (p.empty()) p.assign(4096, 0);
        return p.data();
    }
    uint8_t rd8(uint64_t a) { return page(a)[a & 4095]; }
    void wr8(uint64_t a, uint8_t v) { page(a)[a & 4095] = v; }
    uint32_t rd32(uint64_t a) { uint32_t v; memcpy(&v, page(a) + (a & 4095), 4); return v; }
    void wr32(uint64_t a, uint32_t v) { memcpy(page(a) + (a & 4095), &v, 4); }
    float rdf(uint64_t a) { uint32_t u = rd32(a); float f; memcpy(&f, &u, 4); return f; }
    void wrf(uint64_t a, float f) { uint32_t u; memcpy(&u, &f, 4); wr32(a, u); }
    void read(uint64_t a, void *dst, size_t n) { for (size_t i = 0; i < n; i++) ((uint8_t *)dst)[i] = rd8(a + i); }
    void write(uint64_t a, const void *src, size_t n) { for (size_t i = 0; i < n; i++) wr8(a + i, ((const uint8_t *)src)[i]); }
    void read_line(uint64_t a, uint8_t *dst) { memcpy(dst, page(a) + (a & 4095 & ~63ull), 64); }
    void write_line(uint64_t a, const uint8_t *src, uint64_t mask) {
        uint8_t *p = page(a) + (a & 4095 & ~63ull);
        for (int i = 0; i < 64; i++) if ((mask >> i) & 1) p[i] = src[i];
    }
    // AMO de 32 bits; devolve o valor antigo
    bool resv = false; uint64_t resv_a = 0; uint32_t resv_h = 0;   // LR/SC (uma reserva)
    uint32_t amo(uint64_t a, int op, uint32_t v, uint32_t hart = 0) {
        uint32_t o = rd32(a), n = o;
        if (op == 9) { resv = true; resv_a = a; resv_h = hart; return o; }
        if (op == 10) {
            bool ok = resv && resv_a == a && resv_h == hart;
            resv = false;
            if (ok) wr32(a, v);
            return ok ? 0 : 1;
        }
        if ((resv_a ^ a) < 64) resv = false;
        switch (op) {
        case 0: n = v; break;
        case 1: n = o + v; break;
        case 2: n = o ^ v; break;
        case 3: n = o & v; break;
        case 4: n = o | v; break;
        case 5: n = ((int32_t)o < (int32_t)v) ? o : v; break;
        case 6: n = ((int32_t)o > (int32_t)v) ? o : v; break;
        case 7: n = (o < v) ? o : v; break;
        case 8: n = (o > v) ? o : v; break;
        }
        wr32(a, n);
        return o;
    }
};

struct ElfInfo { uint32_t entry = 0, end = 0; std::unordered_map<std::string, uint32_t> syms; };

// Carrega os segmentos PT_LOAD de um ELF32 RISC-V; 'base' é somado aos endereços.
static inline bool load_elf32(SparseMem &m, const char *path, ElfInfo &info, uint64_t base = 0) {
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "não abriu %s\n", path); return false; }
    std::vector<uint8_t> b;
    fseek(f, 0, SEEK_END); b.resize(ftell(f)); fseek(f, 0, SEEK_SET);
    if (fread(b.data(), 1, b.size(), f) != b.size()) { fclose(f); return false; }
    fclose(f);
    if (b.size() < 52 || memcmp(b.data(), "\x7f" "ELF", 4) || b[4] != 1) { fprintf(stderr, "ELF32 inválido\n"); return false; }
    auto u16 = [&](size_t o) { uint16_t v; memcpy(&v, &b[o], 2); return v; };
    auto u32 = [&](size_t o) { uint32_t v; memcpy(&v, &b[o], 4); return v; };
    info.entry = u32(24);
    uint32_t phoff = u32(28), shoff = u32(32);
    uint16_t phnum = u16(44), shnum = u16(48);
    for (int i = 0; i < phnum; i++) {
        size_t ph = phoff + i * 32;
        if (u32(ph) != 1) continue;
        uint32_t off = u32(ph + 4), va = u32(ph + 8), fsz = u32(ph + 16), msz = u32(ph + 20);
        for (uint32_t k = 0; k < msz; k++) m.wr8(base + va + k, k < fsz ? b[off + k] : 0);
        if (va + msz > info.end) info.end = va + msz;
    }
    // tabela de símbolos
    for (int i = 0; i < shnum; i++) {
        size_t sh = shoff + i * 40;
        if (u32(sh + 4) != 2) continue;   // SHT_SYMTAB
        uint32_t off = u32(sh + 16), sz = u32(sh + 20), link = u32(sh + 24);
        size_t strsh = shoff + link * 40;
        uint32_t stroff = u32(strsh + 16);
        for (uint32_t s = 0; s < sz; s += 16) {
            uint32_t name = u32(off + s), val = u32(off + s + 4);
            info.syms[std::string((const char *)&b[stroff + name])] = val;
        }
    }
    return true;
}
