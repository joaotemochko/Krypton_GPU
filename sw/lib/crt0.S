# Ponto de entrada dos kernels Krypton: cada thread começa aqui.
        .section .text.init
        .globl _start
_start:
        csrr    sp, 0xCCC               # topo da pilha privada (janela LOCAL)
        csrr    a0, 0xCC7               # ponteiro de argumentos
        call    kr_main
        .insn r 0x0B, 0, 0, x0, x0, x0  # KR.EXIT
1:      j       1b
