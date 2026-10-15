/* Imagem de kernel Krypton: código e dados a partir de KR_LOAD_ADDR */
OUTPUT_ARCH("riscv")
ENTRY(_start)
SECTIONS
{
  . = DEFINED(KR_LOAD_ADDR) ? KR_LOAD_ADDR : 0x80000000;
  .text : { *(.text.init) *(.text .text.*) }
  . = ALIGN(64);
  .rodata : { *(.rodata .rodata.* .srodata .srodata.*) }
  . = ALIGN(64);
  .data : { *(.data .data.* .sdata .sdata.*) }
  .tohost : { *(.tohost) }
  . = ALIGN(64);
  __bss_start = .;
  .bss : { *(.bss .bss.* .sbss .sbss.* COMMON) }
  . = ALIGN(64);
  _end = .;
}
