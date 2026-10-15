# Krypton GPU

GPU do **Alchemist RV SoC**, em SystemVerilog. Seus núcleos de shader executam
**RISC-V (RV32IMAF) em modo SIMT**, a mesma família de ISA dos núcleos de CPU
Supernova/Nebula (Big/Little). Assim, shaders e kernels são escritos em C comum e
compilados com o GCC RISC-V de sempre.

- **1 a 8 núcleos Krypton** (parâmetro `NC`), cada um com `NW` warps × `NT` threads
  (padrão 8 × 16), I$/D$, memória compartilhada, TMU, rasterizador e ROP.
- **Pipeline 3D tile-based (TBDR)**: binner em hardware, rasterização em ponto
  fixo com regra top-left, early-Z, interlock por pixel, tile buffers on-chip
  duplos, ROP com blending, texturas bindless com mipmap/trilinear.
  VS/setup/FS são programáveis em C.
- **Computação de uso geral**: workgroups, barreiras, memória compartilhada,
  atômicas no L2, ballot.
- **Integração no SoC**: escravo AXI4-Lite para registradores, mestre AXI4
  (endereço de 64 bits) para a memória, IRQ, GMMU **Sv39** (mesmo formato de
  tabela do Linux nos núcleos Nebula), ring buffer de comandos com fences e
  reset por software.

Pico com a configuração padrão (4 × 8 × 16): 64 lanes FP32 com FMA = 128 FLOP/ciclo.
Com 8 núcleos × 32 lanes: 512 FLOP/ciclo (512 GFLOPS a 1 GHz), 8 quads
rasterizados, 8 amostras bilineares e 8 pixels de ROP por ciclo.

Detalhes de microarquitetura, ISA, registradores e comandos estão em
[docs/ARQUITETURA.md](docs/ARQUITETURA.md).

## Estrutura

```
hw/            RTL (lista de arquivos em hw/files.f)
  pkg/         krypton_pkg (ISA, decodificação, formatos), krypton_fp_pkg (IEEE 754)
  core/        núcleo SIMT, LSU, FDIV/FSQRT
  mem/         L1, L2 (crossbar + bancos), GMMU, mestre AXI4, árbitro
  gfx/         frontend gráfico (binner), backend de pixels, TMU
  top/         krypton_gpu (topo), krypton_sm, processador de comandos, registradores
sw/
  include/     kr.h (intrínsecos dos shaders), kr_gfx.h (pipeline 3D), krypton_hw.h (interface CPU)
  lib/         crt0, linker script e libc mínima dos kernels
  kernels/     VS, setup, FS, vecadd, sgemm, histograma, testes de erro
  tests/       testes SIMT (divergência, barreiras, atômicas)
  soc/         driver bare-metal e demonstração para a CPU Nebula
  rvtest-env/  ambiente riscv-tests para os núcleos de shader
tb/
  unit/        FPU contra a FPU do host
  core/        núcleo isolado: riscv-tests e kernels SIMT
  gpu/         sistema completo via AXI (modelo de memória com respostas fora de ordem)
  soc/         co-simulação Alchemist SoC: Nebula RV64 + Krypton
docs/          arquitetura
tools/         ppm2png
```

## Como rodar

Requer Verilator ≥ 5 e o toolchain `riscv64-unknown-elf` com multilib RV32
(ambos em `/opt/riscv`), além do repositório `../Nebula_Core` para a
co-simulação do SoC e as fontes da riscv-tests.

```sh
make test                 # regressão completa
make fp                   # FPU: 13,5 M vetores aleatórios contra o host
make isa                  # riscv-tests rv32ui/um/ua/uf (4x8 e 8x16 lanes)
make simt                 # divergência, barreiras e atômicas no núcleo isolado
make compute              # vecadd, sgemm, histograma, SIMT no sistema completo
make render               # cena 3D (2 quadros) contra a referência; PPM em build/
make mmu texlod errors    # GMMU, mipmapping, erros/recuperação
make soc                  # CPU Nebula dirigindo a GPU dentro do SoC
make compute NC=8 NW=8 NT=32   # outras configurações
```

`tools/ppm2png.py build/render_gpu_0.ppm out.png 3` converte a imagem.

## Verificação

| Teste | O que verifica | Resultado |
|---|---|---|
| FPU (`tb/unit`) | FMA/add/mul/div/sqrt/conversões/comparações/min-max/classificação, 5 modos de arredondamento e subnormais | 13,5 M vetores, 0 erros |
| riscv-tests | rv32ui, rv32um, rv32ua, rv32uf em todas as lanes | 68/68 (NW=4/NT=8, NW=8/NT=16, NW=4/NT=32) |
| SIMT | laços por thread, `switch`, recursão, ponteiros de função, pilha, FP; resultado comparado bit a bit com o mesmo C rodando no host | idêntico (núcleo isolado e 512 threads em 4 núcleos) |
| Sistema (`tb/gpu`) | vecadd, sgemm 8×8 em memória compartilhada, histograma com atômicas, barreiras; escravo AXI com latências aleatórias, respostas fora de ordem e batidas intercaladas | OK em 2×4×8, 4×8×16 e **8×8×16** |
| Renderização | chão recortado no plano near, cubo com culling, alpha test (late-Z), quad translúcido; registros de triângulo e imagem comparados com um modelo de referência exato | registros idênticos, 0 pixels e 0 profundidades diferentes (192×128, com 2, 4 e 8 núcleos) |
| Mipmapping | LOD pelas derivadas do quad, mip mais próximo e trilinear | 0 pixels diferentes em 7 escalas |
| GMMU | tabelas Sv39 com páginas embaralhadas e uma superpágina de 2 MB | OK |
| Erros | instrução ilegal, comando inválido, falta de MMU, recuperação por reset | detectados, GPU volta a funcionar |
| SoC (`tb/soc`) | Nebula RV64 inicializa a GPU por MMIO, envia comandos, dorme em WFI até a IRQ e confere os resultados | PASS |

![quadro renderizado](docs/render.png)

## Desempenho medido (simulação)

Configuração 4 núcleos × 8 warps × 16 threads, cena de teste a 192×128:
~170 mil ciclos por quadro (~5,9 mil quadros/s a 1 GHz), contra ~365 mil antes
das otimizações de LSU/D$:

- LSU com caminho rápido: um load que acerta numa só linha sai no mesmo ciclo
  em que é aceito.
- Hash XOR no índice das L1: as pilhas dos warps, com passo de 16 KB, caíam no
  mesmo conjunto.
- Leituras de CSR não serializam o warp.
- Duas portas de writeback.

Com 8 núcleos, o mesmo quadro leva ~150 mil ciclos. A cena tem só 24 tiles de
32×32, pouco trabalho para distribuir entre 8 núcleos; em resoluções maiores o
paralelismo de tiles cresce.

Os contadores de gargalo saem com `+krperf` na linha de comando do simulador;
`+krdbg` imprime o estado interno (warps, unidade de pixel, bancos do L2) a
cada 128 mil ciclos.

## Limitações conhecidas

- Não há síntese nem fechamento de timing. As unidades de FP são funções
  combinacionais seguidas de registradores (dependem de retiming), e os arrays
  são inferidos (para ASIC é preciso trocar por macros de SRAM).
- A D$ e a TMU atendem uma falta por vez. O ROP processa 1 pixel por ciclo e o
  rasterizador não pula blocos vazios do retângulo envolvente.
- Recorte só no plano near (feito em software no setup); o resto depende da
  faixa do ponto fixo (guard band).
- Só RGBA8 (cor e textura) e Z float. Sem MSAA e sem compressão de texturas.
- Shaders: sem RVC e sem LR/SC; `fflags` não é acumulado.
- Driver só bare-metal (`sw/soc/krypton_drv.h`); ainda não há driver Linux/DRM.
