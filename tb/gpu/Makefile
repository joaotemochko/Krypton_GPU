# Testes de sistema da GPU Krypton (Verilator)
#   make compute [NC=4 NW=8 NT=16]
ROOT      := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../..)
RISCV     ?= /opt/riscv
VERILATOR ?= $(RISCV)/bin/verilator
CC        := $(RISCV)/bin/riscv64-unknown-elf-gcc
NC        ?= 4
NW        ?= 8
NT        ?= 16
NB        ?= 4
AXI_DW    ?= 128
CFG       := c$(NC)w$(NW)t$(NT)b$(NB)
OUT       ?= $(ROOT)/build/gpu_$(CFG)
KOUT      := $(ROOT)/build/gpu_kernels
SRCS      := $(addprefix $(ROOT)/,$(shell cat $(ROOT)/hw/files.f))
SIM       := $(OUT)/Vkrypton_gpu

VFLAGS := --cc --exe --build -j 16 -O3 $(if $(THREADS),--threads $(THREADS)) --x-assign fast --x-initial fast -Wno-fatal -Wno-WIDTH \
          -Wno-UNUSED -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-CASEINCOMPLETE \
          --top-module krypton_gpu -GNC=$(NC) -GNW=$(NW) -GNT=$(NT) -GNB=$(NB) -GAXI_DW=$(AXI_DW) \
          -CFLAGS "-O2 -std=c++17 -ffp-contract=off -I$(ROOT)/sw/include -DAXI_DW=$(AXI_DW)" $(EXTRA_VFLAGS)

all: $(SIM)

HOSTK := $(OUT)/host_kernels.o
$(HOSTK): host_kernels.c $(ROOT)/sw/kernels/g_vs.c $(ROOT)/sw/kernels/g_setup.c $(wildcard $(ROOT)/sw/include/*.h)
	mkdir -p $(OUT)
	gcc -c -O2 -ffp-contract=off -fno-math-errno -I$(ROOT)/sw/include $< -o $@

$(SIM): $(SRCS) gpu_tb.cpp gpu_sim.h axi_slave.h ../common/kr_mem.h $(wildcard *.h) $(HOSTK)
	@mkdir -p $(OUT)
	$(VERILATOR) $(VFLAGS) -MAKEFLAGS "OPT_FAST='-O2 -march=native'" -LDFLAGS "$(HOSTK) -lm" --Mdir $(OUT) $(SRCS) $(abspath gpu_tb.cpp) $(EXTRA_CPP)

# ---------------- kernels (ligados em 0x01000000) ----------------
KCFLAGS  := -march=rv32imaf_zicsr -mabi=ilp32f -O2 -ffp-contract=off -fno-math-errno \
            -freorder-blocks-algorithm=simple -fno-reorder-blocks-and-partition -I$(ROOT)/sw/include
KLDFLAGS := -static -nostdlib -nostartfiles -Wl,--no-relax -T $(ROOT)/sw/lib/kernel.ld
# endereço de carga de cada kernel (os shaders de um passe gráfico convivem na memória)
kaddr = $(if $(filter g_setup,$1),0x01100000,$(if $(filter g_fs,$1),0x01200000,$(if $(filter g_fs_tex,$1),0x01300000,0x01000000)))
KSRC     := $(wildcard $(ROOT)/sw/kernels/*.c) $(ROOT)/sw/tests/t_simt.c $(ROOT)/sw/tests/t_barrier.c \
            $(ROOT)/sw/tests/t_atomic.c $(ROOT)/sw/tests/t_lrsc.c
KELFS    := $(addprefix $(KOUT)/,$(notdir $(KSRC:.c=.elf)))

vpath %.c $(ROOT)/sw/kernels $(ROOT)/sw/tests

$(KOUT)/%.elf: %.c $(ROOT)/sw/lib/crt0.S $(ROOT)/sw/lib/krlib.c $(wildcard $(ROOT)/sw/include/*.h)
	mkdir -p $(KOUT)
	$(CC) $(KCFLAGS) $(KLDFLAGS) -Wl,--defsym=KR_LOAD_ADDR=$(call kaddr,$*) \
	  $(ROOT)/sw/lib/crt0.S $(ROOT)/sw/lib/krlib.c $< -o $@

kernels: $(KELFS)

compute: $(SIM) kernels compute_simt
	$(SIM) compute $(KOUT)

# resultado da GPU comparado bit a bit com o mesmo C rodando no host
compute_simt: $(SIM) kernels
	$(SIM) simt $(KOUT) $(OUT)/simt.gpu
	gcc -O2 -ffp-contract=off -fno-math-errno -DKR_HOST -I$(ROOT)/sw/include \
	    $(ROOT)/sw/tests/t_simt.c $(ROOT)/sw/tests/host_main.c -lm -o $(OUT)/t_simt.host
	$(OUT)/t_simt.host 512 8192 $(OUT)/simt.ref
	cmp $(OUT)/simt.gpu $(OUT)/simt.ref && echo "simt: GPU == host (512 threads, $(NC) núcleos)"

render: $(SIM) kernels
	$(SIM) render $(KOUT) $(OUT)/render

.PHONY: all kernels compute compute_simt render
