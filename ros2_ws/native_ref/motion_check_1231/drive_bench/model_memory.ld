/* Emulator-only memory layout. No boot vector, MCU address or storage devices. */
ENTRY(scenario)
MEMORY {
  MODEL_CODE (rx) : ORIGIN = 0x00100000, LENGTH = 256K
  MODEL_SRAM (rw) : ORIGIN = 0x20000000, LENGTH = 20K
}
SECTIONS {
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } >MODEL_CODE
  .init_array : { __init_array_start = .; KEEP(*(.init_array*)) __init_array_end = .; } >MODEL_CODE
  .data : { *(.data*) . = ALIGN(4); } >MODEL_SRAM
  .bss : { *(.bss*) *(COMMON) . = ALIGN(4); } >MODEL_SRAM
  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.eh_frame*) *(.comment*) }
}