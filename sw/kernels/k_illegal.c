/* executa uma instrução inválida (teste de erro) */
#include "kr.h"
KR_KERNEL {
    if (kr_gtid() == 5) __asm__ volatile(".word 0x0000707f");
}
