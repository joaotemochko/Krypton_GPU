/* acessa um endereço não mapeado na GMMU (teste de falta) */
#include "kr.h"
KR_KERNEL {
    volatile uint32_t *p = (volatile uint32_t *)0x0BAD0000;
    *p = kr_gtid();
}
