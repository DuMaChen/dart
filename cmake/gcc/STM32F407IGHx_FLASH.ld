/*
 * Linker script for STM32F407IGHx (1024KB Flash, 128KB SRAM, 64KB CCMRAM)
 * Aligned with MDK-ARM/chassis_task/chassis_task.sct and MDK-ARM/startup_stm32f407xx.s
 */

ENTRY(Reset_Handler)

/* Highest address of the user mode stack (top of 128KB SRAM) */
_estack = ORIGIN(RAM) + LENGTH(RAM);

/* Match Keil startup_stm32f407xx.s: Heap_Size = 0x2000, Stack_Size = 0x2000 */
_Min_Heap_Size = 0x2000;
_Min_Stack_Size = 0x2000;

MEMORY
{
  CCMRAM (rw)  : ORIGIN = 0x10000000, LENGTH = 64K
  RAM (rw)     : ORIGIN = 0x20000000, LENGTH = 128K
  FLASH (rx)   : ORIGIN = 0x08000000, LENGTH = 1024K
}

SECTIONS
{
  /* Startup interrupt vector table at 0x08000000 */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  /* Program code (includes ARMCC i.* code sections from prebuilt .lib archives) */
  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(i.*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)

    KEEP (*(.init))
    KEEP (*(.fini))

    . = ALIGN(4);
    _etext = .;
  } >FLASH

  /* Constant read-only data (includes ARMCC .constdata from prebuilt .lib archives) */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    *(.constdata)
    *(.constdata*)
    . = ALIGN(4);
  } >FLASH

  .ARM.extab :
  {
    *(.ARM.extab* .gnu.linkonce.armextab.*)
  } >FLASH

  .ARM :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } >FLASH

  .preinit_array (READONLY) :
  {
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
  } >FLASH

  .init_array (READONLY) :
  {
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
  } >FLASH

  .fini_array (READONLY) :
  {
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
  } >FLASH

  /* Load address of initialized data in FLASH */
  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    *(.RamFunc)
    *(.RamFunc*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  _siccmram = LOADADDR(.ccmram);

  .ccmram :
  {
    . = ALIGN(4);
    _sccmram = .;
    *(.ccmram)
    *(.ccmram*)
    . = ALIGN(4);
    _eccmram = .;
  } >CCMRAM AT> FLASH

  /* Zero-initialized data */
  . = ALIGN(4);
  .bss :
  {
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  /* Ensure enough RAM remains for minimum heap and stack */
  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  /DISCARD/ :
  {
    libc.a ( * )
    libm.a ( * )
    libgcc.a ( * )
  }

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
