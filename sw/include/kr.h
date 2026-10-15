/*
 * kr.h — intrínsecos dos núcleos de shader Krypton (RV32IMAF + extensões Krypton).
 *
 * Compilado com -DKR_HOST, o mesmo código roda no host (uma thread por vez), o
 * que permite usar o kernel como seu próprio modelo de referência.
 */
#ifndef KR_H
#define KR_H

#include <stdint.h>

#ifndef KR_HOST
/* ------------------------------------------------------------------------- */
/* GPU                                                                       */
/* ------------------------------------------------------------------------- */
#define KR_CSR_READ(n) ({ uint32_t __r; __asm__ volatile("csrr %0, " #n : "=r"(__r)); __r; })

static inline uint32_t kr_tid(void)     { return KR_CSR_READ(0xCC0); } /* lane no warp          */
static inline uint32_t kr_wid(void)     { return KR_CSR_READ(0xCC1); } /* warp no núcleo        */
static inline uint32_t kr_cid(void)     { return KR_CSR_READ(0xCC2); } /* núcleo                */
static inline uint32_t kr_nt(void)      { return KR_CSR_READ(0xCC3); } /* threads por warp      */
static inline uint32_t kr_nw(void)      { return KR_CSR_READ(0xCC4); } /* warps por núcleo      */
static inline uint32_t kr_nc(void)      { return KR_CSR_READ(0xCC5); } /* núcleos               */
static inline uint32_t kr_gtid(void)    { return KR_CSR_READ(0xCC6); } /* id global da thread   */
static inline void    *kr_args(void)    { return (void *)KR_CSR_READ(0xCC7); }
static inline uint32_t kr_group(void)   { return KR_CSR_READ(0xCC8); } /* id do workgroup       */
static inline uint32_t kr_ltid(void)    { return KR_CSR_READ(0xCC9); } /* id local no workgroup */
static inline uint32_t kr_gsize(void)   { return KR_CSR_READ(0xCCA); } /* threads por workgroup */
static inline void    *kr_smem(void)    { return (void *)KR_CSR_READ(0xCCB); }
static inline uint32_t kr_ngroups(void) { return KR_CSR_READ(0xCCD); }
static inline uint32_t kr_cycle(void)   { return KR_CSR_READ(0xC00); }

/* termina a thread */
static inline void kr_exit(void) { __asm__ volatile(".insn r 0x0B, 0, 0, x0, x0, x0" ::: "memory"); }
/* barreira do workgroup (todas as threads devem chegar convergidas) */
static inline void kr_barrier(void) { __asm__ volatile(".insn r 0x0B, 0, 1, x0, x0, x0" ::: "memory"); }
/* máscara das threads do warp em execução com p != 0 */
static inline uint32_t kr_ballot(int p) {
    uint32_t r; __asm__ volatile(".insn r 0x0B, 0, 2, %0, %1, x0" : "=r"(r) : "r"(p)); return r;
}

/* ---- gráficos ---- */
#define KR_FRAG_DONE    0x80000000u   /* não há mais fragmentos              */
#define KR_FRAG_VALID   0x40000000u   /* a lane recebeu um pixel de um quad  */
#define KR_FRAG_COVERED 0x20000000u   /* escrever o pixel (zere para descartar) */
#define KR_FRAG_OWNED   0x10000000u   /* a lane é dona do pixel (não alterar)   */
#define KR_FRAG_X(f)    ((f) & 0x3FFF)
#define KR_FRAG_Y(f)    (((f) >> 14) & 0x3FFF)
/* Todo fragmento recebido deve passar por kr_rop/kr_rop_z/kr_discard. */

static inline uint32_t kr_frag(void) {
    uint32_t r; __asm__ volatile(".insn r 0x0B, 0, 3, %0, x0, x0" : "=r"(r) :: "memory"); return r;
}
static inline float kr_frag_l1(void) { uint32_t u = KR_CSR_READ(0xCD0); float f; __builtin_memcpy(&f, &u, 4); return f; }
static inline float kr_frag_l2(void) { uint32_t u = KR_CSR_READ(0xCD1); float f; __builtin_memcpy(&f, &u, 4); return f; }
static inline float kr_frag_z(void)  { uint32_t u = KR_CSR_READ(0xCD2); float f; __builtin_memcpy(&f, &u, 4); return f; }
static inline const void *kr_frag_tri(void) { return (const void *)KR_CSR_READ(0xCD3); }

/* escreve o fragmento (frag = valor de kr_frag; sem KR_FRAG_COVERED o fragmento é descartado) */
static inline void kr_rop(uint32_t frag, uint32_t rgba) {
    __asm__ volatile(".insn r 0x0B, 0, 4, x0, %0, %1" :: "r"(frag), "r"(rgba) : "memory");
}
/* descarta o fragmento (libera o pixel sem escrever) */
static inline void kr_discard(uint32_t frag) { kr_rop(frag & ~KR_FRAG_COVERED, 0); }
/* idem, com profundidade calculada pelo shader (estado late-Z) */
static inline void kr_rop_z(uint32_t frag, uint32_t rgba, float z) {
    __asm__ volatile(".insn r4 0x2B, 2, 0, x0, %0, %1, %2" :: "r"(frag), "r"(rgba), "f"(z) : "memory");
}
/* amostra textura: LOD automático pelas derivadas do quad */
static inline uint32_t kr_tex(float u, float v, const void *desc) {
    uint32_t r; __asm__ volatile(".insn r4 0x2B, 0, 0, %0, %1, %2, %3" : "=r"(r) : "f"(u), "f"(v), "r"(desc) : "memory");
    return r;
}
/* amostra textura no nível 0 */
static inline uint32_t kr_texl(float u, float v, const void *desc) {
    uint32_t r; __asm__ volatile(".insn r4 0x2B, 1, 0, %0, %1, %2, %3" : "=r"(r) : "f"(u), "f"(v), "r"(desc) : "memory");
    return r;
}

#define KR_KERNEL void kr_main(void)

#else
/* ------------------------------------------------------------------------- */
/* Host (modelo de referência)                                               */
/* ------------------------------------------------------------------------- */
extern uint32_t kr_host_gtid, kr_host_nthreads, kr_host_args;
static inline uint32_t kr_gtid(void)  { return kr_host_gtid; }
static inline void    *kr_args(void)  { return (void *)(uintptr_t)kr_host_args; }
static inline uint32_t kr_ltid(void)  { return kr_host_gtid; }
static inline uint32_t kr_tid(void)   { return kr_host_gtid; }
static inline uint32_t kr_gsize(void) { return kr_host_nthreads; }
static inline uint32_t kr_group(void) { return 0; }
static inline void     kr_barrier(void) {}
#define KR_KERNEL void kr_main(void)
#endif

#endif
