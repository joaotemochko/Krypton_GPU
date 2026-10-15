// Modelo de escravo AXI4 (memória) para o testbench da GPU Krypton.
//  - latência aleatória por transação, ready aleatórios;
//  - leituras de IDs diferentes respondidas fora de ordem e com batidas intercaladas;
//  - mesma ID sempre em ordem (regra AXI).
#pragma once
#include "../common/kr_mem.h"
#include <algorithm>
#include <deque>
#include <random>
#include <vector>

template <int DWB>   // bytes por batida
struct AxiSlave {
    struct Rd { uint32_t id; uint64_t addr; int beats, beat; uint64_t t; };
    struct Aw { uint32_t id; uint64_t addr; int beats; };
    struct B  { uint32_t id; uint64_t t; };
    struct Wb { uint8_t d[DWB]; uint64_t strb; bool last; };

    SparseMem &mem;
    std::mt19937 rng;
    std::vector<Rd> rd;
    std::deque<Aw> aw;
    std::deque<B> bq;
    std::deque<Wb> wq;                 // batidas W ainda sem endereço
    int cur = -1;                      // transação de leitura em saída
    int wbeat = 0;
    uint8_t wbuf[64];
    uint64_t wmask = 0;
    // parâmetros
    int lat_min = 10, lat_max = 60, ready_pct = 85;
    bool interleave = true;
    uint64_t rd_bytes = 0, wr_bytes = 0;

    AxiSlave(SparseMem &m, unsigned seed = 7) : mem(m), rng(seed) {}

    bool coin(int pct) { return (int)(rng() % 100) < pct; }
    uint64_t lat() { return lat_min + rng() % (lat_max - lat_min + 1); }

    // escolhe a próxima leitura elegível (a mais antiga de cada ID, aleatória entre IDs)
    int pick_rd(uint64_t now) {
        std::vector<int> cand;
        for (size_t i = 0; i < rd.size(); i++) {
            bool older_same = false;
            for (size_t j = 0; j < i; j++) if (rd[j].id == rd[i].id) older_same = true;
            if (!older_same && rd[i].t <= now) cand.push_back((int)i);
        }
        if (cand.empty()) return -1;
        return cand[rng() % cand.size()];
    }
};
