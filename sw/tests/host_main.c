/* Executa um kernel no host, thread a thread, e grava kr_out (modelo de referência). */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
uint32_t kr_host_gtid, kr_host_nthreads, kr_host_args;
extern uint32_t kr_out[];
extern void kr_main(void);
int main(int argc, char **argv) {
    unsigned n = atoi(argv[1]), words = atoi(argv[2]);
    kr_host_nthreads = n;
    for (unsigned t = 0; t < n; t++) { kr_host_gtid = t; kr_main(); }
    FILE *f = fopen(argv[3], "wb");
    fwrite(kr_out, 4, words, f);
    fclose(f);
    return 0;
}
