# =============================================================================
# GPU Krypton — fluxo de verificação (Verilator + toolchain RISC-V em /opt/riscv)
#
#   make fp           FPU binary32: vetores aleatórios contra a FPU do host
#   make isa          riscv-tests rv32ui/um/ua/uf no núcleo SIMT (NW, NT)
#   make simt         kernels C: divergência, barreiras, atômicas (núcleo isolado)
#   make compute      sistema completo: vecadd, sgemm, histograma, barreiras, SIMT
#   make render       cena 3D (2 quadros) comparada pixel a pixel com a referência
#   make mmu          GMMU Sv39 (páginas embaralhadas + superpágina)
#   make texlod       mipmapping (LOD pelas derivadas do quad, trilinear)
#   make errors       instrução ilegal, comando inválido, falta de MMU + recuperação
#   make soc          co-simulação Alchemist SoC: CPU Nebula RV64 dirigindo a GPU
#   make test         tudo acima (configuração pequena e padrão)
#
#   Configuração do sistema: NC (núcleos 1..8), NW (warps), NT (threads/warp)
# =============================================================================
NC ?= 4
NW ?= 8
NT ?= 16
CFG := NC=$(NC) NW=$(NW) NT=$(NT)
SIM := build/gpu_c$(NC)w$(NW)t$(NT)b4/Vkrypton_gpu
K   := build/gpu_kernels

fp:
	$(MAKE) -C tb/unit fp N=1000000

isa:
	$(MAKE) -C tb/core isa NW=4 NT=8
	$(MAKE) -C tb/core isa NW=8 NT=16

simt:
	$(MAKE) -C tb/core simt NW=4 NT=8

gpu:
	$(MAKE) -C tb/gpu kernels $(CFG)
	$(MAKE) -C tb/gpu $(CFG)

compute: gpu
	$(MAKE) -C tb/gpu compute $(CFG)

compute_simt: gpu
	$(MAKE) -C tb/gpu compute_simt $(CFG)

render: gpu
	$(SIM) render $(K) build/render 192 128 2

mmu: gpu
	$(SIM) mmu $(K)

texlod: gpu
	$(SIM) texlod $(K)

errors: gpu
	$(SIM) errors $(K)

soc:
	$(MAKE) -C tb/gpu kernels
	$(MAKE) -C tb/soc run

test: fp isa simt
	$(MAKE) compute mmu texlod errors NC=2 NW=4 NT=8
	$(MAKE) compute render mmu texlod errors
	$(MAKE) soc
	@echo "== regressão Krypton: OK =="

.PHONY: fp isa simt gpu compute render mmu texlod errors soc test
