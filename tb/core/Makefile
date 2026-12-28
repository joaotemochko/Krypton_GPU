# Testbench do núcleo Krypton isolado + riscv-tests (rv32ui/um/ua/uf)
ROOT      := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../..)
RISCV     ?= /opt/riscv
VERILATOR ?= $(RISCV)/bin/verilator
CC        := $(RISCV)/bin/riscv64-unknown-elf-gcc
NW        ?= 4
NT        ?= 8
OUT       ?= $(ROOT)/build/core_w$(NW)t$(NT)
RVT       ?= $(abspath $(ROOT)/../Nebula_Core/build/riscv-tests)
TOUT      := $(ROOT)/build/rvtests

SRCS := $(ROOT)/hw/pkg/krypton_pkg.sv $(ROOT)/hw/pkg/krypton_fp_pkg.sv \
        $(ROOT)/hw/mem/krypton_ram.sv $(ROOT)/hw/core/krypton_fma_pipe.sv $(ROOT)/hw/core/krypton_fpu_lane.sv \
        $(ROOT)/hw/core/krypton_fdivsqrt.sv $(ROOT)/hw/mem/krypton_icache.sv \
        $(ROOT)/hw/core/krypton_int_lane.sv $(ROOT)/hw/core/krypton_lsu.sv $(ROOT)/hw/core/krypton_core.sv core_tb_top.sv

VFLAGS := --cc --exe --build -j 16 -O3 --x-assign fast --x-initial fast -Wno-fatal -Wno-WIDTH \
          -Wno-UNUSED -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-CASEINCOMPLETE \
          --top-module core_tb_top -GNW=$(NW) -GNT=$(NT) \
          -CFLAGS "-O2 -std=c++17 -DNW=$(NW) -DNT=$(NT)"

SIM := $(OUT)/Vcore_tb_top

all: $(SIM)

$(SIM): $(SRCS) core_tb.cpp ../common/kr_mem.h
	@mkdir -p $(OUT)
	$(VERILATOR) $(VFLAGS) --Mdir $(OUT) $(SRCS) $(abspath core_tb.cpp)

# ---------------- riscv-tests ----------------
UI := simple add addi and andi auipc beq bge bgeu blt bltu bne jal jalr lb lbu lh lhu lui lw \
      or ori sb sh sll slli slt slti sltiu sltu sra srai srl srli sub sw xor xori ld_st st_ld
UM := mul mulh mulhsu mulhu div divu rem remu
UA := amoadd_w amoand_w amomax_w amomaxu_w amomin_w amominu_w amoor_w amoswap_w amoxor_w lrsc
UF := fadd fclass fcmp fcvt fcvt_w fdiv fmadd fmin ldst move recoding
TESTS := $(addprefix rv32ui-,$(UI)) $(addprefix rv32um-,$(UM)) $(addprefix rv32ua-,$(UA)) $(addprefix rv32uf-,$(UF))
ELFS  := $(addprefix $(TOUT)/,$(addsuffix .elf,$(TESTS)))

$(TOUT)/test_macros.h: $(RVT)/isa/macros/scalar/test_macros.h
	mkdir -p $(TOUT)
	cp $< $@

$(TOUT)/%.elf: $(TOUT)/test_macros.h
	$(CC) -march=rv32imaf_zicsr -mabi=ilp32f -static -nostdlib -nostartfiles \
	  -I$(TOUT) -I$(ROOT)/sw/rvtest-env -I$(RVT)/env -T $(ROOT)/sw/lib/kernel.ld \
	  $(RVT)/isa/$(word 1,$(subst -, ,$*))/$(word 2,$(subst -, ,$*)).S -o $@

rvtests: $(ELFS)

# um processo por teste, em paralelo; o log de cada um fica em $(TOUT)
isa: $(SIM) rvtests
	@printf '%s\n' $(TESTS) | xargs -P 8 -I{} sh -c ' \
	  case {} in rv32ua-*) cfg="1 1";; rv32ui-s*|rv32ui-ld_st|rv32ui-st_ld|rv32uf-ldst) cfg="1 $(NT)";; *) cfg="$(NW) $(NT)";; esac; \
	  L=$(OUT)/{}.log; if $(SIM) $(TOUT)/{}.elf $$cfg > $$L 2>&1; then echo ok; else echo "FALHOU: {}: $$(tail -1 $$L)"; fi' > $(OUT)/isa.res; \
	grep FALHOU $(OUT)/isa.res; pass=$$(grep -c '^ok' $(OUT)/isa.res); \
	echo "riscv-tests NW=$(NW) NT=$(NT): $$pass de $(words $(TESTS)) passaram"; test $$pass -eq $(words $(TESTS))

.PHONY: all rvtests isa

# ---------------- kernels SIMT em C ----------------
KCFLAGS := -march=rv32imaf_zicsr -mabi=ilp32f -O2 -ffp-contract=off \
           -fno-math-errno -freorder-blocks-algorithm=simple -fno-reorder-blocks-and-partition -I$(ROOT)/sw/include
KLDFLAGS := -static -nostdlib -nostartfiles -Wl,--no-relax -T $(ROOT)/sw/lib/kernel.ld
KOUT := $(ROOT)/build/kernels

$(KOUT)/%.elf: $(ROOT)/sw/tests/%.c $(ROOT)/sw/lib/crt0.S $(ROOT)/sw/lib/krlib.c $(ROOT)/sw/include/kr.h
	mkdir -p $(KOUT)
	$(CC) $(KCFLAGS) $(KLDFLAGS) $(ROOT)/sw/lib/crt0.S $(ROOT)/sw/lib/krlib.c $< -o $@

$(KOUT)/%.host: $(ROOT)/sw/tests/%.c $(ROOT)/sw/tests/host_main.c
	mkdir -p $(KOUT)
	gcc -O2 -ffp-contract=off -fno-math-errno -DKR_HOST -I$(ROOT)/sw/include $^ -lm -o $@

NTH := $$(( $(NW) * $(NT) ))
simt: $(SIM) $(KOUT)/t_simt.elf $(KOUT)/t_simt.host $(KOUT)/t_barrier.elf $(KOUT)/t_atomic.elf
	$(SIM) $(KOUT)/t_simt.elf $(NW) $(NT) $(KOUT)/t_simt.gpu $$(( $(NTH) * 16 ))
	$(KOUT)/t_simt.host $(NTH) $$(( $(NTH) * 16 )) $(KOUT)/t_simt.ref
	cmp $(KOUT)/t_simt.gpu $(KOUT)/t_simt.ref && echo "t_simt: GPU == host"
	$(SIM) $(KOUT)/t_barrier.elf $(NW) $(NT)
	$(SIM) $(KOUT)/t_atomic.elf $(NW) $(NT)

.PHONY: simt
