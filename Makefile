# =============================================================================
# GPU Krypton — fluxo de verificação (Verilator + toolchain RISC-V em /opt/riscv)
#
#   make fp           FPU binary32: vetores aleatórios contra a FPU do host
#   make isa          riscv-tests rv32ui/um/ua/uf no núcleo SIMT (NW, NT)
#   make simt         kernels C: divergência, barreiras, atômicas (núcleo isolado)
#   make compute      sistema completo: vecadd, sgemm, histograma, barreiras, SIMT
#   make render       cena 3D (2 quadros) comparada pixel a pixel com a referência
#   make game         cena de jogo (terreno, malhas, BC1/BC3, folhagem, fumaça, HUD), idem; GW=, GH=
#   make texfmt       formatos de textura e mipmaps contra o amostrador de referência
#   make mmu          GMMU Sv39 (páginas embaralhadas + superpágina)
#   make texlod       mipmapping (LOD pelas derivadas do quad, trilinear)
#   make errors       instrução ilegal, comando inválido, falta de MMU + recuperação
#   make soc          Alchemist RV SoC: CPU RV64 dirigindo a GPU (CPU=nebula|supernova): computação e jogo
#   make syn          síntese em Nangate45 (Yosys) e caminhos críticos (OpenSTA)
#   make power        consumo num quadro do jogo, com a atividade medida em simulação
#   make test         tudo acima (configuração pequena e padrão)
#
#   Configuração do sistema: NC (núcleos 1..8), NW (warps), NT (threads/warp)
# =============================================================================
NC ?= 4
NW ?= 8
NT ?= 16
GW ?= 320
GH ?= 180
CPU ?= nebula
CLK ?= 3.3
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

game: gpu
	$(SIM) game $(K) build/game $(GW) $(GH) 1

texfmt: gpu
	$(SIM) texfmt $(K) 35 1

lrsc: gpu
	$(SIM) lrsc $(K)

mmu: gpu
	$(SIM) mmu $(K)

texlod: gpu
	$(SIM) texlod $(K)

errors: gpu
	$(SIM) errors $(K)

soc:
	$(MAKE) -C tb/gpu kernels
	$(MAKE) -C tb/gpu
	$(MAKE) -C tb/soc run game CPU=$(CPU)

syn:
	python3 syn/flow.py synth $(CFG)
	python3 syn/flow.py timing $(CFG)

power:
	syn/atividade.sh build/atividade.json
	python3 syn/flow.py power build/atividade.json CLK=$(CLK)

test: fp isa simt
	$(MAKE) compute lrsc mmu texlod texfmt errors render NC=2 NW=4 NT=8
	$(MAKE) compute lrsc render game mmu texlod texfmt errors
	$(MAKE) soc CPU=nebula
	$(MAKE) soc CPU=supernova
	@echo "== regressão Krypton: OK =="

.PHONY: fp isa simt gpu compute compute_simt render game texfmt lrsc mmu texlod errors soc syn power test
