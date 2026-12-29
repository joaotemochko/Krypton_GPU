# GPU Krypton — arquitetura

Este documento descreve a microarquitetura e a interface de programação da GPU
Krypton do Alchemist RV SoC. O RTL fica em `hw/`, o software em `sw/` e os
testbenches em `tb/`.

## 1. Visão geral

```
                    AXI4-Lite (regs)        IRQ ──► PLIC/MEIP da CPU (Nebula/Supernova)
                          │
   ┌──────────────────────┴───────────────────────────────────────────────────┐
   │  krypton_regs ──► krypton_cp (ring buffer, DISPATCH/DRAW/FENCE/CACHE)    │
   │                       │ lança warps            │ draw                     │
   │       ┌───────────────┼───────────┐     ┌──────┴──────┐                   │
   │   ┌───┴───┐       ┌───┴───┐   ┌───┴───┐ │ krypton_gfx │ binner + tiles    │
   │   │  SM 0 │  ...  │  SM n │   │  ...  │ └──────┬──────┘                   │
   │   └───┬───┘       └───┬───┘   └───┬───┘        │                          │
   │       └──────────┬────┴───────────┴────────────┘                          │
   │          krypton_l2 (crossbar + NB bancos não-bloqueantes)                │
   │                  │                                                        │
   │   krypton_gmmu (Sv39) ── krypton_axi_mem (mestre AXI4, 64 bits de end.)   │
   └──────────────────┼───────────────────────────────────────────────────────┘
                      ▼
                 memória do SoC
```

Cada **SM** (`krypton_sm`) contém:

| Bloco | Módulo | Função |
|---|---|---|
| Núcleo SIMT | `krypton_core` | NW warps × NT threads, RV32IMAF + extensões Krypton |
| Lanes | `krypton_int_lane`, `krypton_fpu_lane`, `krypton_fdivsqrt` | ALU/MUL/DIV, FMA em pipeline (`krypton_fma_pipe`), FDIV/FSQRT |
| I$ | `krypton_icache` | 16 KB, 2 vias com previsão de via, entrega 2 instruções |
| LSU + D$ | `krypton_lsu` | D$ de 16 KB, 4 vias, write-through, 8 faltas em voo; coalescência por linha, memória compartilhada, pilha entrelaçada |
| TMU | `krypton_tmu` | 2 amostras bilineares/ciclo, trilinear, mipmaps, BC1/BC3/565/L8/A8, cache com prefetching |
| Raster | `krypton_raster` | busca de triângulos, setup, varredura hierárquica, interpolação |
| Pixels | `krypton_pixel` | early-Z, ordem por senhas, 2 tile buffers, ROP de 4 pixels/ciclo, resolve |

Parâmetros principais (`krypton_gpu`):

| Parâmetro | Padrão | Faixa testada | Significado |
|---|---|---|---|
| `NC` | 4 | 1–8 | núcleos Krypton (SMs) |
| `NW` | 8 | 4–8 | warps por núcleo |
| `NT` | 16 | 8–32 | threads (lanes) por warp |
| `NB` | 4 | 4 | bancos do L2 |
| `L2_BANK_KB` | 64 | — | tamanho de cada banco |
| `TILE` | 32 | 32 | tamanho do tile de renderização |
| `AXI_DW` | 128 | 128 | largura de dados do AXI4 |

Desempenho de pico (por ciclo): `NC × NT` lanes FP32 com FMA, ou seja
2·NC·NT FLOP/ciclo (128 com a configuração padrão; 512 com 8 núcleos × 32
lanes). Cada núcleo também entrega 2 pixels rasterizados, 2 amostras bilineares e
4 pixels de ROP por ciclo.

## 2. Núcleo de shader (SIMT RISC-V)

### Pipeline

1. **SCHED**: escolhe, por round-robin, um warp pronto e busca a instrução do
   PC do grupo de threads ativo. O warp fica travado até o decode (instruções
   comuns) ou até a resolução (desvios, saltos, `KR.EXIT`, `KR.BAR`,
   `KR.FRAG` e escrita de CSR).
2. **FETCH**: I$ com acerto em 1 ciclo; até 2 instruções consecutivas se o warp
   está convergido.
3. **DECODE**: decodifica para um buffer de 4 entradas por warp.
4. **ISSUE**: dois escalonadores, um para os warps pares e outro para os ímpares,
   cada um com seu banco de registradores. Cada um escolhe um warp sem dependências
   no scoreboard (x0–x31, f0–f31) e lê só os operandos usados das lanes ativas.
5. **EXEC**: as unidades funcionais são ALU (1 ciclo), MUL (2), DIV iterativo
   (32), FPU (5: FMA fundido e conversões), FDIV/FSQRT (2 bits por ciclo), LSU,
   SFU e TEX. Desvios e eventos da SFU mudam o PC no ciclo seguinte à resolução.
   Uma unidade não acionada vê operandos zerados.
6. **WB**: um resultado por ciclo em cada banco de registradores.

### Divergência: min-PC + pontos de reconvergência

Cada thread tem o próprio PC, e o warp sempre executa o grupo de threads vivas
com o **menor PC**. Em código estruturado, como o que o GCC gera, isso
reconverge sozinho nos pontos de junção, sem instruções de split/join. Por isso
qualquer C (laços com contagem por thread, `switch`, recursão, ponteiros de
função) roda corretamente.

`KR.FRAG` e `KR.BAR` são **pontos de reconvergência**: um grupo parcial que
chega a eles fica estacionado até todas as threads vivas do warp chegarem ao
mesmo PC. Se nenhuma outra thread puder avançar, o grupo estacionado de menor
PC executa assim mesmo, o que garante progresso. Isso impede que lanes
divergentes bloqueiem o warp esperando fragmentos enquanto outras lanes do
mesmo warp seguram pixels à espera do ROP.

Enquanto o warp está convergido, só um PC por warp é mantido. Os PCs por thread e a
árvore que acha o menor PC só são usados depois de uma divergência (2 ciclos a mais
por evento).

### ISA

RV32IMAF + Zicsr, sem RVC. LR/SC e as AMOs `.W` são executados no L2. O FP é
IEEE 754 com arredondamento correto nos 5 modos e suporte a subnormais; `fflags`
acumula por thread e `frm` é do warp. Loads e stores têm de ser alinhados ao seu
tamanho: os bits baixos do endereço são ignorados.

Extensões Krypton (`sw/include/kr.h`):

| Instrução | Codificação | Semântica |
|---|---|---|
| `KR.EXIT` | custom-0, f7=0 | termina as threads em execução |
| `KR.BAR` | custom-0, f7=1 | barreira do workgroup (ponto de reconvergência) |
| `KR.BALLOT rd, rs1` | custom-0, f7=2 | rd = máscara das threads com rs1≠0 |
| `KR.FRAG rd` | custom-0, f7=3 | obtém até NT/4 quads do rasterizador |
| `KR.ROP rs1, rs2` | custom-0, f7=4 | escreve o fragmento (rs1 = valor do FRAG, rs2 = RGBA8) |
| `KR.TEX rd, u, v, desc` | custom-1, f3=0 | amostra textura com LOD pelas derivadas do quad |
| `KR.TEXL rd, u, v, desc` | custom-1, f3=1 | amostra o nível 0 |
| `KR.ROPD rs1, rs2, fz` | custom-1, f3=2 | ROP com profundidade do shader |

Valor de `KR.FRAG`: `[31]` fim, `[30]` válido, `[29]` cobre/escrever, `[28]`
dono do pixel, `[27:26]` senha de ordem do pixel, `[25:13]` y, `[12:0]` x. Sem fragmentos disponíveis, a
instrução é cancelada e refeita (replay), o que libera a SFU para os
`KR.ROP` de outros warps.

CSRs de leitura (0xCC0–0xCD3): `tid`, `wid`, `cid`, `nt`, `nw`, `nc`,
`gtid`, `args`, `group`, `ltid`, `gsize`, `smem`, `stack`, `ngroups`, e
por lane após `KR.FRAG`: baricêntricas l1/l2, z e o ponteiro do triângulo.

### Espaços de memória (VA de 32 bits por thread)

| Janela | Uso |
|---|---|
| `0xFF00_0000` | memória compartilhada do workgroup (on-chip) |
| `0xFE00_0000` | pilha/local privado: remapeado de forma entrelaçada por lane, então a mesma palavra de todas as lanes cai numa só linha |
| demais | memória global (L1 → L2 → GMMU → AXI) |

## 3. Hierarquia de memória

- **L1 D$** (na LSU): write-through, não bloqueante, com 8 faltas em voo. Aloca em
  store só quando o store cobre a linha inteira (pilha de um warp). Cada warp tem um
  contexto; as lanes são agrupadas por linha (1 grupo por ciclo). AMOs são executadas
  no L2.
- **L2**: crossbar NP→NB, bancos write-back/write-allocate e **não-bloqueantes**
  (8 MSHRs por banco, replay por ordem de idade, o que preserva a ordem por
  endereço). Dois estágios: etiquetas, depois dados. Escrita de linha inteira aloca sem buscar. Há proteção de hazard
  leitura-após-write-back, e flush/invalidação por comando.
- **GMMU**: tabelas Sv39 (mesmo formato de PTE do Linux nos núcleos Nebula),
  páginas de 4 KB e superpáginas de 2 MB/1 GB, TLB totalmente associativa de
  16 entradas, permissões R/W. Em falta, a GPU para e sinaliza a IRQ de erro.
  Com a MMU desligada, PA = `MEM_BASE` + VA.
- **AXI4**: mestre com IDs por cliente, leituras fora de ordem com montagem
  por ID (aceita batidas intercaladas) e W antes de AW.

## 4. Pipeline gráfico (TBDR)

```
 DISPATCH g_vs      vértices  ──► posição na tela (24.8) + atributos
 DISPATCH g_setup   triângulos ──► culling, recorte (near e banda de guarda),
                                   registros kr_tri_t (ordem preservada; o recorte encadeia extras)
 DRAW               binner (HW) ──► listas por tile
                    por SM: tile ──► raster ──► early-Z ──► fila de quads
                            KR.FRAG ──► FS (C) ──► KR.TEX ──► KR.ROP
                            ROP: late-Z, blending ──► tile buffer ──► resolve
```

- **Binner** (`krypton_gfx`): anexa cada triângulo, em ordem, às listas dos
  tiles do seu retângulo envolvente que alguma aresta deixa cobrir. As listas são cadeias de chunks de 64 B,
  e o contador e o chunk corrente de cada tile ficam on-chip.
- **Rasterizador**: equações de aresta em ponto fixo 24.8 com regra top-left,
  rejeição de blocos 8×8, faixas de 8×2 pixels por ciclo e interpolação de 2 pixels
  por ciclo. Baricêntricas lineares e Z em FP32 (int64→float, mul,
  FMA).
- **Ordem por pixel**: cada fragmento recebe uma senha do seu pixel. Até 3 fragmentos
  do mesmo pixel são sombreados ao mesmo tempo, e o ROP os aplica na ordem das senhas
  (ordem das primitivas para blending e Z).
- **Early-Z** no tile buffer. Quads totalmente ocultos não são sombreados.
- **Estado do ROP por triângulo** (função e escrita de Z, blending com 10
  fatores, late-Z para shaders com `discard`), então vários draws com estados
  diferentes convivem num único passe de tiles.
- **Tile buffers**: 2 por SM (um rasteriza enquanto o outro drena e grava),
  RGBA8 + Z float, fast-clear por bit.
- **Texturas bindless**: o descritor de 64 B fica em memória, então cada draw
  usa as suas. RGBA8 (linear ou em blocos 4×4), RGB565, L8, A8, BC1 e BC3; wrap
  repeat/clamp/mirror; mipmap mais próximo ou trilinear. A cache guarda os blocos
  comprimidos.

Formatos (`sw/include/krypton_hw.h`): `kr_tri_t` (64 B), `kr_rt_t` (render
target) e `kr_tex_t` (textura).

## 5. Interface com a CPU

### Registradores (AXI4-Lite)

| Offset | Nome | |
|---|---|---|
| 0x000 | ID | `0x4B525931` ("KRY1") |
| 0x004 | CONFIG | núcleos, warps, threads, bancos L2 |
| 0x008 | STATUS | ocupada, erro de instrução, falta de MMU, erro AXI, comando inválido |
| 0x00C | CONTROL | [0] reset por software, [1] limpa erros |
| 0x010–0x01C | RB_BASE, RB_SIZE, RB_WPTR (doorbell), RB_RPTR | ring buffer |
| 0x020/0x024 | IRQ_STATUS (W1C) / IRQ_ENABLE | fence, erro, falta de MMU |
| 0x028 | FENCE_VALUE | último fence concluído |
| 0x02C/0x030 | LOCAL_BASE / STACK_LOG2 | área de pilhas |
| 0x034/0x038 | MEM_BASE | base física com a MMU desligada |
| 0x03C–0x04C | MMU_CTRL, MMU_ROOT, MMU_FAULT_VA/CAUSE | GMMU |
| 0x050–0x058 | ERR_PC, ERR_INSTR, ERR_WHERE | instrução ilegal |
| 0x080+ | PERF[0..15] | ciclos, instruções, L2, TLB, triângulos, quads, pixels, amostras |

### Comandos (32 B no ring buffer)

| Opcode | Parâmetros |
|---|---|
| `DISPATCH` 0x01 | pc, args, nº de workgroups, threads por workgroup (≤ NW·NT) |
| `DRAW` 0x02 | tri_base, tri_count, rt_desc, fs_pc, fs_args, bin_pool, bin_pool_size |
| `FENCE` 0x03 | endereço, valor; flag IRQ. Faz flush + invalidação do L2 antes |
| `CACHE` 0x04 | flush L2, invalida L2, invalida L1s |

Os comandos executam em ordem; com `KR_DISPATCH_ASYNC`, o próximo `DISPATCH` não espera
o anterior. `DISPATCH` e `DRAW` invalidam as L1 no início.
Um workgroup que não cabe num núcleo gera o erro "comando inválido".

### Integração no Alchemist RV SoC

`tb/soc/alchemist_soc_top.sv` instancia o cluster da CPU (`nebula_axi_top` ou
`supernova_axi_top`) e a Krypton lado a lado. O mapa usado na co-simulação é:

| Região | Endereço | Atributo (PMA da CPU) |
|---|---|---|
| RAM da CPU | 0x8000_0000 | cacheável |
| Registradores da GPU | 0x1100_0000 (4 KB) | IO |
| Memória compartilhada CPU↔GPU | 0x8800_0000 (128 MB), `MEM_BASE` da GPU | IO (não-cacheável) |
| IRQ da GPU | interrupção externa de máquina do hart 0 | |

O driver bare-metal (`sw/soc/krypton_drv.h`) inicializa a GPU, escreve
comandos no ring, toca o doorbell, dorme em `WFI` até a IRQ e confere o
fence.

Sobre ele, `sw/soc/krypton_gfx.h` oferece uma API gráfica mínima (`krg_begin`,
`krg_draw`, `krg_end`) com 2 quadros em voo. Só o hart 0 roda o programa.

## 6. Síntese e consumo

`syn/flow.py` sintetiza cada módulo em separado (sv2v + Yosys, Nangate45) e guarda os
resultados em `build/syn`:

- `synth`: área, flip-flops e clock gates. As memórias de `krypton_ram.sv` viram macros
  (`KRAM_`, `KRF_`, `KRW_`) com área, tempo e energia de `sram_model()`.
- `timing`: caminhos críticos por bloco no OpenSTA, com o modelo de carga de fios da
  biblioteca. Entradas e saídas entre blocos de topo não são restringidas.
- `power`: aplica a atividade de `syn/atividade.sh` aos registradores, às saídas das
  memórias e às entradas de cada bloco. Requer OpenSTA 3 (a versão 2.3 ignora a
  atividade dos pinos internos). Memórias: acessos medidos × energia por acesso.

Regras do RTL para a síntese: arrays grandes sempre por `krypton_ram_1r1w`,
`krypton_rf_3r1w` ou `krypton_rf_1w`; estado com escrita por elemento agrupado em
linhas que compartilhem um clock gate (ver `krypton_tile_tags`).
