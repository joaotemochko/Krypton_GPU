# Testes unitários da Krypton (Verilator)
ROOT      := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../..)
RISCV     ?= /opt/riscv
VERILATOR ?= $(RISCV)/bin/verilator
N         ?= 1000000
OUT       ?= $(ROOT)/build/unit
VFLAGS    := --cc --exe --build -j 16 -O3 --x-assign fast --x-initial fast -Wno-fatal \
             -Wno-WIDTH -Wno-UNUSED -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY \
             -Wno-CASEINCOMPLETE -CFLAGS "-O2 -std=c++17 -frounding-math"

FP_SRCS := $(addprefix $(ROOT)/hw/,pkg/krypton_pkg.sv pkg/krypton_fp_pkg.sv core/krypton_fma_pipe.sv \
           core/krypton_fpu_lane.sv core/krypton_fdivsqrt.sv) fp_unit_top.sv

all: fp

fp: $(OUT)/fp/Vfp_unit_top
	@for s in 1 2 3 4 5 6 7 8; do $(OUT)/fp/Vfp_unit_top $$(( $(N) / 8 )) $$s & p="$$p $$!"; done; \
	  for i in $$p; do wait $$i || exit 1; done

$(OUT)/fp/Vfp_unit_top: $(FP_SRCS) fp_unit_tb.cpp
	@mkdir -p $(OUT)/fp
	$(VERILATOR) $(VFLAGS) --top-module fp_unit_top --Mdir $(OUT)/fp $(FP_SRCS) $(abspath fp_unit_tb.cpp)

.PHONY: all fp
