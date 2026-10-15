# Co-simulação do Alchemist RV SoC: Nebula (RV64, CPU) + Krypton (GPU)
#   make run       compila o RTL, o programa da CPU e os kernels e executa a demonstração
ROOT      := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../..)
NEBULA    ?= $(abspath $(ROOT)/../Nebula_Core)
RISCV     ?= /opt/riscv
VERILATOR ?= $(RISCV)/bin/verilator
CC        := $(RISCV)/bin/riscv64-unknown-elf-gcc
OUT       ?= $(ROOT)/build/soc
KOUT      := $(ROOT)/build/gpu_kernels
GPU_NC ?= 2
GPU_NW ?= 4
GPU_NT ?= 8

NEB_SRCS := $(addprefix $(NEBULA)/rtl/,common/nebula_pkg.sv common/nebula_csr.sv \
            frontend/nebula_rvc_expander.sv frontend/nebula_decoder.sv frontend/nebula_fetch.sv \
            cache/nebula_icache.sv memory/nebula_tlb.sv memory/nebula_pma.sv memory/nebula_pmp.sv \
            memory/nebula_ptw.sv backend/nebula_lsu.sv backend/nebula_div.sv fpu/nebula_fpu.sv \
            core/nebula_core_full.sv cluster/nebula_interconnect.sv cluster/nebula_cluster.sv \
            wrapper/nebula_axi_bridge.sv wrapper/nebula_axi_top.sv)
KRY_SRCS := $(addprefix $(ROOT)/,$(shell cat $(ROOT)/hw/files.f))

# mapa físico (PMA) do SoC: ROM, finisher, CLINT, PLIC, UART, RAM, regs da GPU, memória compartilhada
PMA_BASE := 448'h880000000000001100000000000080000000000000100000000000000c000000000000020000000000000010000000000000001000
PMA_SIZE := 448'h800000000000000001000000000100000000000000000010000000000400000000000000100000000000000100000000000001000
PMA_ATTR := 24'h27924d

SIM := $(OUT)/Valchemist_soc_top
$(SIM): $(NEB_SRCS) $(KRY_SRCS) alchemist_soc_top.sv soc_tb.cpp
	$(VERILATOR) --cc --exe --build -j 16 -O3 --x-assign fast --x-initial fast -Wno-fatal -Wno-WIDTH \
	  -Wno-UNUSED -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-CASEINCOMPLETE -Wno-IMPORTSTAR \
	  --top-module alchemist_soc_top -GGPU_NC=$(GPU_NC) -GGPU_NW=$(GPU_NW) -GGPU_NT=$(GPU_NT) \
	  -GPMA_BASE="$(PMA_BASE)" -GPMA_SIZE="$(PMA_SIZE)" -GPMA_ATTR="$(PMA_ATTR)" \
	  -CFLAGS "-O2 -std=c++17 -I$(NEBULA)/tb/sim -DNCORES=1" --Mdir $(OUT) \
	  $(NEB_SRCS) $(KRY_SRCS) alchemist_soc_top.sv $(abspath soc_tb.cpp)

CPU_ELF := $(OUT)/soc_demo.elf
$(CPU_ELF): $(ROOT)/sw/soc/soc_demo.c $(ROOT)/sw/soc/krypton_drv.h $(ROOT)/sw/soc/crt0.S $(ROOT)/sw/soc/link.ld
	mkdir -p $(OUT)
	$(CC) -march=rv64imafdc_zicsr -mabi=lp64d -mcmodel=medany -O2 -ffp-contract=off -nostdlib -nostartfiles \
	  -I$(ROOT)/sw/include -T$(ROOT)/sw/soc/link.ld $(ROOT)/sw/soc/crt0.S $< -o $@

# kernels da GPU para a demonstração (ligados em endereços diferentes)
$(OUT)/k_vecadd.elf $(OUT)/k_hist.elf: $(OUT)/%.elf: $(ROOT)/sw/kernels/%.c
	mkdir -p $(OUT)
	$(RISCV)/bin/riscv64-unknown-elf-gcc -march=rv32imaf_zicsr -mabi=ilp32f -O2 -ffp-contract=off \
	  -I$(ROOT)/sw/include -static -nostdlib -nostartfiles -Wl,--no-relax -T $(ROOT)/sw/lib/kernel.ld \
	  -Wl,--defsym=KR_LOAD_ADDR=$(if $(filter k_hist,$*),0x01400000,0x01000000) \
	  $(ROOT)/sw/lib/crt0.S $(ROOT)/sw/lib/krlib.c $< -o $@

run: $(SIM) $(CPU_ELF) $(OUT)/k_vecadd.elf $(OUT)/k_hist.elf
	$(SIM) $(CPU_ELF) --gpu=$(OUT)/k_vecadd.elf --gpu=$(OUT)/k_hist.elf

.PHONY: run
