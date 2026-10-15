# Testes unitários da Krypton (Verilator)
ROOT      := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../..)
RISCV     ?= /opt/riscv
VERILATOR ?= $(RISCV)/bin/verilator
OUT       ?= $(ROOT)/build/unit
VFLAGS    := --cc --exe --build -j 16 -O3 --x-assign fast --x-initial fast -Wno-fatal \
             -Wno-WIDTH -Wno-UNUSED -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY \
             -Wno-CASEINCOMPLETE -CFLAGS "-O2 -std=c++17 -frounding-math"

FP_SRCS := $(ROOT)/hw/pkg/krypton_fp_pkg.sv $(ROOT)/hw/core/krypton_fdivsqrt.sv fp_unit_top.sv

all: fp

fp: $(OUT)/fp/Vfp_unit_top
	$(OUT)/fp/Vfp_unit_top $(N)

$(OUT)/fp/Vfp_unit_top: $(FP_SRCS) fp_unit_tb.cpp
	$(VERILATOR) $(VFLAGS) --top-module fp_unit_top --Mdir $(OUT)/fp $(FP_SRCS) $(abspath fp_unit_tb.cpp)

.PHONY: all fp
