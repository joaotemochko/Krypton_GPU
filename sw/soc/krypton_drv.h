/*
 * krypton_drv.h — driver bare-metal mínimo da GPU Krypton para as CPUs RV64 do
 * Alchemist RV SoC (Nebula e Supernova: só usa RV64I, Zicsr e WFI em modo M).
 *
 * Mapa do Alchemist RV SoC (simulação):
 *   KR_MMIO_BASE  registradores da GPU (AXI4-Lite)
 *   KR_SHM_BASE   memória física vista pela GPU (VA da GPU = PA - KR_SHM_BASE),
 *                 não-cacheável para a CPU (PMA) para dispensar manutenção de cache.
 * A IRQ da GPU está ligada à interrupção externa de máquina (MEIP) do hart 0.
 */
#ifndef KRYPTON_DRV_H
#define KRYPTON_DRV_H
#include <stdint.h>
#include "krypton_hw.h"

#ifndef KR_MMIO_BASE
#define KR_MMIO_BASE 0x11000000UL
#endif
#ifndef KR_SHM_BASE
#define KR_SHM_BASE  0x88000000UL
#endif
/* pilhas das threads da GPU (1 KB cada): têm de caber na memória compartilhada (128 MB) */
#ifndef KR_LOCAL_VA
#define KR_LOCAL_VA  0x07000000u
#endif

typedef struct {
    uint32_t rb_va, rb_size, wptr, fence_va, fence_seq;
    uint32_t rptr;        /* última leitura de RB_RPTR (evita uma leitura MMIO por comando) */
} kr_dev_t;

static inline void kr_wr(uint32_t off, uint32_t v) { *(volatile uint32_t *)(KR_MMIO_BASE + off) = v; }
static inline uint32_t kr_rd(uint32_t off) { return *(volatile uint32_t *)(KR_MMIO_BASE + off); }
/* ponteiro da CPU para um endereço virtual da GPU */
static inline void *kr_ptr(uint32_t va) { return (void *)(KR_SHM_BASE + va); }

static inline int kr_init(kr_dev_t *d, uint32_t rb_va, uint32_t rb_size, uint32_t fence_va) {
    if (kr_rd(KR_REG_ID) != 0x4B525931) return -1;
    kr_wr(KR_REG_CONTROL, 1);                       /* reset por software */
    kr_wr(KR_REG_MEM_BASE_LO, (uint32_t)KR_SHM_BASE);
    kr_wr(KR_REG_MEM_BASE_HI, (uint32_t)(KR_SHM_BASE >> 32));
    kr_wr(KR_REG_RB_BASE, rb_va);
    kr_wr(KR_REG_RB_SIZE, rb_size);
    kr_wr(KR_REG_LOCAL_BASE, KR_LOCAL_VA);
    kr_wr(KR_REG_STACK_LOG2, 10);
    kr_wr(KR_REG_IRQ_STATUS, 7);
    kr_wr(KR_REG_IRQ_ENABLE, 7);
    d->rb_va = rb_va; d->rb_size = rb_size; d->wptr = 0; d->fence_va = fence_va; d->fence_seq = 0; d->rptr = 0;
    return 0;
}

/* põe um comando no anel sem avisar a GPU; espera se o anel estiver cheio */
static inline void kr_queue(kr_dev_t *d, const kr_cmd_t *c) {
    uint32_t next = (d->wptr + 32) & (d->rb_size - 1);
    if (next == d->rptr) {
        __asm__ volatile("fence w, o" ::: "memory");
        kr_wr(KR_REG_RB_WPTR, d->wptr);
        while ((d->rptr = kr_rd(KR_REG_RB_RPTR)) == next) ;
    }
    volatile uint32_t *dst = (volatile uint32_t *)kr_ptr(d->rb_va + d->wptr);
    for (int i = 0; i < 8; i++) dst[i] = c->w[i];
    d->wptr = next;
}
/* avisa a GPU de todos os comandos já enfileirados */
static inline void kr_kick(kr_dev_t *d) {
    __asm__ volatile("fence w, o" ::: "memory");   /* comandos visíveis antes do doorbell */
    kr_wr(KR_REG_RB_WPTR, d->wptr);
}
static inline void kr_submit(kr_dev_t *d, const kr_cmd_t *c) { kr_queue(d, c); kr_kick(d); }

static inline void kr_dispatch(kr_dev_t *d, uint32_t pc, uint32_t args, uint32_t groups, uint32_t gsize) {
    kr_cmd_t c = {{KR_CMD_DISPATCH, pc, args, groups, gsize, 0, 0, 0}};
    kr_submit(d, &c);
}

static inline uint32_t kr_fence(kr_dev_t *d) {
    kr_cmd_t c = {{KR_CMD_FENCE | KR_FENCE_IRQ, d->fence_va, ++d->fence_seq, 0, 0, 0, 0, 0}};
    kr_submit(d, &c);
    return d->fence_seq;
}

/* dorme (WFI) até a IRQ da GPU; devolve 0 se o fence chegou, <0 em erro */
static inline int kr_wait(kr_dev_t *d, uint32_t seq) {
    __asm__ volatile("csrs mie, %0" :: "r"(1ul << 11));   /* MEIE: WFI acorda com a IRQ */
    for (;;) {
        uint32_t st = kr_rd(KR_REG_IRQ_STATUS);
        if (st) kr_wr(KR_REG_IRQ_STATUS, st);
        if (st & 6) return -(int)st;
        if ((int32_t)(kr_rd(KR_REG_FENCE_VALUE) - seq) >= 0) return 0;   /* aceita fences posteriores */
        __asm__ volatile("wfi");
    }
}
#endif
