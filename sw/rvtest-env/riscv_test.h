// Ambiente riscv-tests para os núcleos de shader Krypton (SIMT, sem modo M).
// Cada thread grava seu resultado em tohost[gtid]: 1 = passou, (n<<1)|1 = falhou no teste n.
#ifndef _ENV_KRYPTON_H
#define _ENV_KRYPTON_H

#define RVTEST_RV64U  .macro init; .endm
#define RVTEST_RV64UF .macro init; .endm
#define RVTEST_RV32U  .macro init; .endm
#define RVTEST_RV32UF .macro init; .endm

#define TESTNUM gp

#define KR_EXIT .insn r 0x0B, 0, 0, x0, x0, x0

#define RVTEST_CODE_BEGIN                                   \
        .section .text.init;                                \
        .align 6;                                           \
        .globl _start;                                      \
_start:                                                     \
        li TESTNUM, 0;                                      \
        init;

#define RVTEST_CODE_END KR_EXIT

#define KR_REPORT                                           \
        fence;                                              \
        csrr t0, 0xCC6;                                     \
        slli t0, t0, 2;                                     \
        la t1, tohost;                                      \
        add t1, t1, t0;                                     \
        sw TESTNUM, 0(t1);                                  \
        fence;                                              \
        KR_EXIT;

#define RVTEST_PASS                                         \
        li TESTNUM, 1;                                      \
        KR_REPORT

#define RVTEST_FAIL                                         \
1:      beqz TESTNUM, 1b;                                   \
        sll TESTNUM, TESTNUM, 1;                            \
        or TESTNUM, TESTNUM, 1;                             \
        KR_REPORT

#define EXTRA_DATA

#define RVTEST_DATA_BEGIN                                   \
        EXTRA_DATA                                          \
        .pushsection .tohost,"aw",@progbits;                \
        .align 6; .global tohost; tohost: .space 1024;      \
        .popsection;                                        \
        .align 4; .global begin_signature; begin_signature:

#define RVTEST_DATA_END .align 4; .global end_signature; end_signature:

#endif
