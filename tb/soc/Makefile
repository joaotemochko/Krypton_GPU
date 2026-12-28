# Co-simulação do Alchemist RV SoC: CPU RV64 (Nebula ou Supernova) + Krypton (GPU)
#   make run  CPU=nebula|supernova   vecadd e histograma controlados pela CPU
#   make game CPU=nebula|supernova   quadros 3D; o último é conferido com o modelo de referência
#   NCPU=n põe n núcleos no cluster (o programa roda no hart 0)
ROOT      := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../..)
CPU       ?= nebula
NCPU      ?= 1
NEBULA    ?= $(abspath $(ROOT)/../Nebula_Core)
SUPERNOVA ?= $(abspath $(ROOT)/../Supernova_Core)
RISCV     ?= /opt/riscv
VERILATOR ?= $(RISCV)/bin/verilator
CC        := $(RISCV)/bin/riscv64-unknown-elf-gcc
OUT       ?= $(ROOT)/build/soc_$(CPU)$(if $(filter-out 1,$(NCPU)),_x$(NCPU))
KOUT      := $(ROOT)/build/gpu_kernels
.DEFAULT_GOAL := run
GPU_NC ?= 2
GPU_NW ?= 4
GPU_NT ?= 8

ifeq ($(CPU),nebula)
CPU_DIR  := $(NEBULA)
CPU_SRCS := $(addprefix $(NEBULA)/rtl/,common/nebula_pkg.sv common/nebula_csr.sv \
            frontend/nebula_rvc_expander.sv frontend/nebula_decoder.sv frontend/nebula_fetch.sv \
            cache/nebula_icache.sv memory/nebula_tlb.sv memory/nebula_pma.sv memory/nebula_pmp.sv \
            memory/nebula_ptw.sv backend/nebula_lsu.sv backend/nebula_div.sv fpu/nebula_fpu.sv \
            core/nebula_core_full.sv cluster/nebula_interconnect.sv cluster/nebula_cluster.sv \
            wrapper/nebula_axi_bridge.sv wrapper/nebula_axi_top.sv)
CPU_NAME := Nebula
else ifeq ($(CPU),supernova)
CPU_DIR  := $(SUPERNOVA)
CPU_SRCS := $(addprefix $(SUPERNOVA)/rtl/,common/supernova_pkg.sv common/supernova_csr.sv \
            frontend/supernova_rvc_expander.sv frontend/supernova_decoder.sv frontend/supernova_fetch.sv \
            cache/supernova_icache.sv memory/supernova_tlb.sv memory/supernova_pma.sv memory/supernova_pmp.sv \
            memory/supernova_ptw.sv backend/supernova_lsu.sv backend/supernova_rename.sv backend/supernova_iq.sv \
            backend/supernova_div.sv core/supernova_core.sv \
            cluster/supernova_interconnect.sv cluster/supernova_cluster.sv \
            wrapper/supernova_axi_bridge.sv wrapper/supernova_axi_top.sv)
CPU_NAME := Supernova
# A FPU original decide entre DIV e SQRT no último ciclo pela entrada 'op', que o núcleo já trocou
# pela instrução FP seguinte: fdiv/fsqrt saem com o expoente errado. Compila uma cópia corrigida
# (o repositório do Supernova não é alterado); se ele já tiver a correção (l_div), usa como está.
CPU_FPU  := $(OUT)/supernova_fpu.sv
CPU_SRCS += $(CPU_FPU)
$(CPU_FPU): $(SUPERNOVA)/rtl/fpu/supernova_fpu.sv patches/supernova_fpu_div_op.patch
	@mkdir -p $(OUT)
	if grep -q l_div $<; then cp $< $@; else patch -s -o $@ $< patches/supernova_fpu_div_op.patch; fi
CPU_DEF  := +define+KR_CPU_SUPERNOVA
else
$(error CPU deve ser nebula ou supernova)
endif
KRY_SRCS := $(addprefix $(ROOT)/,$(shell cat $(ROOT)/hw/files.f))

# mapa físico (PMA) do SoC: ROM, finisher, CLINT, PLIC, UART, RAM, regs da GPU, memória compartilhada
PMA_BASE := 448'h880000000000001100000000000080000000000000100000000000000c000000000000020000000000000010000000000000001000
PMA_SIZE := 448'h800000000000000001000000000100000000000000000010000000000400000000000000100000000000000100000000000001000
PMA_ATTR := 24'h27924d

SIM := $(OUT)/Valchemist_soc_top
$(SIM): $(CPU_SRCS) $(KRY_SRCS) alchemist_soc_top.sv soc_tb.cpp
	@mkdir -p $(OUT)
	$(VERILATOR) --cc --exe --build -j 16 -O3 --x-assign fast --x-initial fast -Wno-fatal -Wno-WIDTH -Wno-USEBEFOREDECL \
	  -Wno-UNUSED -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-CASEINCOMPLETE -Wno-IMPORTSTAR \
	  $(CPU_DEF) --top-module alchemist_soc_top -GNCPU=$(NCPU) -GGPU_NC=$(GPU_NC) -GGPU_NW=$(GPU_NW) -GGPU_NT=$(GPU_NT) \
	  -GPMA_BASE="$(PMA_BASE)" -GPMA_SIZE="$(PMA_SIZE)" -GPMA_ATTR="$(PMA_ATTR)" \
	  -CFLAGS "-O2 -std=c++17 -I$(CPU_DIR)/tb/sim -DNCORES=$(NCPU)" -MAKEFLAGS "OPT_FAST='-O2 -march=native'" --Mdir $(OUT) \
	  $(CPU_SRCS) $(KRY_SRCS) alchemist_soc_top.sv $(abspath soc_tb.cpp)

$(OUT)/soc_%.elf: $(ROOT)/sw/soc/soc_%.c $(wildcard $(ROOT)/sw/soc/*.h $(ROOT)/sw/include/*.h) $(ROOT)/sw/soc/crt0.S $(ROOT)/sw/soc/link.ld
	@mkdir -p $(OUT)
	$(CC) -march=rv64imafdc_zicsr -mabi=lp64d -mcmodel=medany -O2 -ffp-contract=off -nostdlib -nostartfiles \
	  -DKR_CPU_NAME='"$(CPU_NAME)"' $(GAME_DEFS) -I$(ROOT)/sw/include -T$(ROOT)/sw/soc/link.ld $(ROOT)/sw/soc/crt0.S $< -o $@

# kernels da GPU para a demonstração (ligados em endereços diferentes)
$(OUT)/k_vecadd.elf $(OUT)/k_hist.elf: $(OUT)/%.elf: $(ROOT)/sw/kernels/%.c
	mkdir -p $(OUT)
	$(RISCV)/bin/riscv64-unknown-elf-gcc -march=rv32imaf_zicsr -mabi=ilp32f -O2 -ffp-contract=off -freorder-blocks-algorithm=simple \
	  -I$(ROOT)/sw/include -static -nostdlib -nostartfiles -Wl,--no-relax -T $(ROOT)/sw/lib/kernel.ld \
	  -Wl,--defsym=KR_LOAD_ADDR=$(if $(filter k_hist,$*),0x01400000,0x01000000) \
	  $(ROOT)/sw/lib/crt0.S $(ROOT)/sw/lib/krlib.c $< -o $@

run: $(SIM) $(OUT)/soc_demo.elf $(OUT)/k_vecadd.elf $(OUT)/k_hist.elf
	$(SIM) $(OUT)/soc_demo.elf --gpu=$(OUT)/k_vecadd.elf --gpu=$(OUT)/k_hist.elf

# o verificador é o testbench da GPU (qualquer configuração serve)
game: $(SIM) $(OUT)/soc_game.elf
	$(MAKE) -C $(ROOT)/tb/gpu all kernels
	$(SIM) $(OUT)/soc_game.elf --gpu=$(KOUT)/g_vs.elf --gpu=$(KOUT)/g_setup.elf --gpu=$(KOUT)/g_fs.elf --dump=$(OUT)/game.bin
	$(ROOT)/build/gpu_c4w8t16b4/Vkrypton_gpu memcheck $(OUT)/game.bin $(OUT)/game

.PHONY: run game
