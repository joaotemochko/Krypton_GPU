# Krypton GPU

GPU do **Alchemist RV SoC**, em SystemVerilog. Seus núcleos de shader executam
**RISC-V (RV32IMAF) em modo SIMT**, a mesma família de ISA dos núcleos de CPU
Supernova/Nebula (Big/Little). Assim, shaders e kernels são escritos em C comum e
compilados com o GCC RISC-V de sempre.

- **1 a 8 núcleos Krypton** (parâmetro `NC`), cada um com `NW` warps × `NT` threads
  (padrão 8 × 16), I$/D$, memória compartilhada, TMU, rasterizador e ROP.
- **Pipeline 3D tile-based (TBDR)**: binner em hardware, rasterização em ponto
  fixo com regra top-left e rejeição de blocos vazios, early-Z, ordem por pixel,
  tile buffers on-chip duplos, ROP de 4 pixels/ciclo com blending, texturas
  bindless com mipmap/trilinear em RGBA8, RGB565, L8, A8, BC1 e BC3.
  VS/setup/FS são programáveis em C.
- **Computação de uso geral**: workgroups, barreiras, memória compartilhada,
  atômicas no L2, ballot.
- **Integração no SoC**: escravo AXI4-Lite para registradores, mestre AXI4
  (endereço de 64 bits) para a memória, IRQ, GMMU **Sv39** (mesmo formato de
  tabela do Linux nos núcleos Nebula), ring buffer de comandos com fences e
  reset por software.

Pico com a configuração padrão (4 × 8 × 16): 64 lanes FP32 com FMA = 128 FLOP/ciclo.
Cada núcleo emite até 2 instruções de warp, filtra 2 amostras bilineares,
rasteriza 2 pixels e grava 4 pixels no ROP por ciclo.

Detalhes de microarquitetura, ISA, registradores e comandos estão em
[docs/ARQUITETURA.md](docs/ARQUITETURA.md).

## Estrutura

```
hw/            RTL (lista de arquivos em hw/files.f)
  pkg/         krypton_pkg (ISA, decodificação, formatos), krypton_fp_pkg (IEEE 754)
  core/        núcleo SIMT, lanes inteiras e de FP, LSU com D$, FDIV/FSQRT
  mem/         I$, L2 (crossbar + bancos), GMMU, mestre AXI4, árbitro, modelos de SRAM
  gfx/         frontend gráfico (binner), rasterizador, backend de pixels, TMU
  top/         krypton_gpu (topo), krypton_sm, processador de comandos, registradores
sw/
  include/     kr.h (intrínsecos dos shaders), kr_gfx.h (pipeline 3D), krypton_hw.h (interface CPU)
  lib/         crt0, linker script e libc mínima dos kernels
  kernels/     VS, setup, FS, vecadd, sgemm, histograma, testes de erro
  tests/       testes SIMT (divergência, barreiras, atômicas)
  soc/         driver bare-metal, API gráfica (krypton_gfx.h) e demonstrações para a CPU
  rvtest-env/  ambiente riscv-tests para os núcleos de shader
tb/
  unit/        FPU contra a FPU do host
  core/        núcleo isolado: riscv-tests e kernels SIMT
  gpu/         sistema completo via AXI (modelo de memória com respostas fora de ordem)
  soc/         co-simulação do Alchemist RV SoC: Nebula ou Supernova + Krypton
syn/           síntese (Yosys), timing e consumo (OpenSTA) em Nangate45
docs/          arquitetura
tools/         ppm2png
```

## Como rodar

Requer Verilator ≥ 5 e o toolchain `riscv64-unknown-elf` com multilib RV32
(ambos em `/opt/riscv`, ou no diretório da variável `RISCV`), além dos
repositórios `../Nebula_Core` e `../Supernova_Core` para a co-simulação do SoC.
As fontes da riscv-tests vêm do `Nebula_Core`.

```sh
make test                 # regressão completa
make fp                   # FPU: vetores aleatórios contra o host
make isa                  # riscv-tests rv32ui/um/ua/uf (4x8 e 8x16 lanes)
make simt                 # divergência, barreiras e atômicas no núcleo isolado
make compute              # vecadd, sgemm, histograma, SIMT no sistema completo
make render               # cena 3D (2 quadros) contra a referência; PPM em build/
make game GW=1280 GH=720  # cena de jogo contra a referência
make mmu texlod texfmt errors   # GMMU, mipmapping, formatos de textura, erros/recuperação
make soc CPU=nebula       # CPU dirigindo a GPU no SoC: computação e jogo
make soc CPU=supernova
make syn                  # síntese e caminhos críticos (yosys, sv2v, sta)
make power                # consumo no quadro do jogo com atividade medida
make compute NC=8 NW=8 NT=32   # outras configurações
```

`tools/ppm2png.py build/render_gpu_0.ppm out.png 3` converte a imagem.

## Verificação

| Teste | O que verifica | Resultado |
|---|---|---|
| FPU (`tb/unit`) | FMA/add/mul/div/sqrt/conversões/comparações/min-max/classificação, 5 modos de arredondamento e subnormais | 15,7 M vetores, 0 erros |
| riscv-tests | rv32ui, rv32um, rv32ua, rv32uf em todas as lanes | 69/69 (NW=4/NT=8 e NW=8/NT=16) |
| SIMT | laços por thread, `switch`, recursão, ponteiros de função, pilha, FP; resultado comparado bit a bit com o mesmo C rodando no host | idêntico (núcleo isolado e 512 threads em 4 núcleos) |
| Sistema (`tb/gpu`) | vecadd, sgemm 8×8 em memória compartilhada, histograma com atômicas, barreiras; escravo AXI com latências aleatórias, respostas fora de ordem e batidas intercaladas | OK em 2×4×8, 4×8×16 e **8×8×16** |
| Renderização | chão recortado no plano near, cubo com culling, alpha test (late-Z), quad translúcido; registros de triângulo e imagem comparados com um modelo de referência exato | registros idênticos, 0 pixels e 0 profundidades diferentes (192×128, com 2 e 4 núcleos) |
| Jogo (`make game`) | primeira pessoa sobre um terreno: 2.992 triângulos, 34 draws, BC1/BC3/565 com mipmaps, folhagem (late-Z), fumaça e HUD com blending | 0 pixels e 0 profundidades diferentes em 320×180, 640×360 e 1280×720 (e com 2 e 8 núcleos) |
| Formatos de textura | 35 texturas aleatórias por execução (formato, tamanho, wrap, mipmap) | 143 mil amostras idênticas |
| LR/SC | contadores e travas disputados por todas as threads | OK |
| Mipmapping | LOD pelas derivadas do quad, mip mais próximo e trilinear | 0 pixels diferentes em 7 escalas |
| GMMU | tabelas Sv39 com páginas embaralhadas e uma superpágina de 2 MB | OK |
| Erros | instrução ilegal, comando inválido, falta de MMU, recuperação por reset | detectados, GPU volta a funcionar |
| SoC (`tb/soc`) | Nebula **ou** Supernova RV64 inicializa a GPU por MMIO, envia comandos, dorme em WFI até a IRQ, confere os resultados e roda um laço de jogo com 2 quadros em voo | PASS nos dois (com 1 e com 2 harts); o quadro final é idêntico à referência |

![quadro renderizado](docs/render.png)

![cena de jogo a 1280x720](docs/jogo.png)

## Desempenho medido (simulação)

Cena de jogo, 4 núcleos × 8 warps × 16 threads, memória externa simulada com
latência aleatória. O tempo usa 303 MHz, a frequência estimada na síntese abaixo.

| Resolução | Versão anterior | Atual | Ganho | Tempo a 303 MHz |
|---|---|---|---|---|
| 320×180 | 1.862.405 ciclos | 150.241 ciclos | 12,4× | 0,5 ms |
| 640×360 | 4.629.253 ciclos | 371.425 ciclos | 12,5× | 1,2 ms |
| 1280×720 | não medido | 1.237.217 ciclos | — | 4,1 ms (~245 quadros/s) |

A versão anterior não tinha os formatos comprimidos: nela a mesma cena usa texturas
RGBA8 sem mipmaps. Parte do ganho, portanto, vem dos formatos e dos mipmaps.
Com 8 núcleos, 640×360 leva 258.273 ciclos. É uma cena pequena, com shader simples;
um jogo real terá mais geometria, texturas e passes.

De onde vem o ganho:

- emissão dupla (warps pares e ímpares), FMA em pipeline e busca de 2 instruções;
- D$ e TMU com várias faltas em voo; stores e loads que não bloqueiam os outros warps;
- atributos lidos do vértice pelo fragment shader, em vez de copiados por triângulo;
- rasterizador hierárquico e binner que descarta tiles vazios;
- até 3 fragmentos do mesmo pixel sombreados ao mesmo tempo, com ordem garantida no ROP.

Os contadores de gargalo saem com `+krperf` na linha de comando do simulador;
`+krdbg` imprime o estado interno (warps, unidade de pixel, bancos do L2) a
cada 128 mil ciclos.

## Síntese, frequência e consumo (estimativas)

Nangate45 (45 nm, 1,1 V, 25 °C, canto típico), configuração 4 × 8 × 16. Yosys para a
síntese e OpenSTA 3.2 para timing e consumo. **São números pós-síntese**: não houve
posicionamento, roteamento nem árvore de relógio, e o OpenLane não foi executado. Os
caminhos que cruzam de um bloco de topo para outro não foram verificados.

| | |
|---|---|
| Frequência | ~300 MHz (caminho mais longo: despacho → FPU, 306 MHz) |
| Área | 6,2 mm² de lógica + 12,7 mm² de memórias |
| Potência média no jogo a 303 MHz | **0,89 W** (0,15 W de fuga) |
| Energia por quadro de 320×180 | ~0,44 mJ |

| Bloco | mW | | Bloco | mW |
|---|---|---|---|---|
| 4 núcleos de shader | 542 | | L2 (4 bancos) | 63 |
| 4 backends de pixel | 158 | | Binner, CP, AXI, GMMU, registradores | 8 |
| 4 TMUs | 114 | | Árbitros | 3 |

O consumo usa a atividade medida em 12 janelas de 600 ciclos ao longo de um quadro
(`syn/atividade.sh`), propagada pelo OpenSTA. As memórias não são macros reais: área,
tempo e energia vêm de um modelo analítico (`sram_model` em `syn/flow.py`), e a energia
da árvore de relógio é uma suposição. Glitches e a DRAM externa não entram na conta.
Use os números para comparar versões e achar desperdícios, não como previsão de um chip.

Medidas de economia no RTL: clock gating automático (só ~10% dos flip-flops recebem
relógio num ciclo médio), operandos isolados por unidade, banco de registradores que só
lê operandos usados e lanes ativas, I$ com previsão de via, D$ que lê só a via do acerto
e fast-clear por pixel.

## Compatibilidade com Nebula e Supernova

O mesmo driver e a mesma API gráfica rodam nos dois núcleos (`make soc CPU=...`), sem
alterar os repositórios deles. Dois pontos dependem desses repositórios:

- **Supernova**: a FPU lê a entrada `op` no último ciclo de `fdiv`/`fsqrt`, quando ela já
  pertence à instrução seguinte, e o resultado pode sair com o expoente errado. A
  co-simulação compila uma cópia corrigida
  ([supernova_fpu_div_op.patch](tb/soc/patches/supernova_fpu_div_op.patch)); a correção
  precisa ir para o `Supernova_Core`.
- **Ambos** usam sinais antes da declaração, o que o Verilator 5.055 trata como erro. O
  Makefile do SoC desliga esse aviso.

## Limitações conhecidas

- Sem layout: falta posicionamento, roteamento e fechamento de timing com macros de
  SRAM reais.
- Render target só RGBA8 + Z float, sem MSAA e sem textura de profundidade.
- Shaders sem RVC; loads e stores precisam estar alinhados.
- O setup e o recorte são feitos em software, por um kernel na GPU.
- A memória compartilhada CPU↔GPU é não cacheável na CPU. O programa de demonstração
  usa só o hart 0.
- Driver só bare-metal (`sw/soc/krypton_drv.h`, `krypton_gfx.h`); ainda não há driver
  Linux/DRM nem Vulkan/OpenGL.
