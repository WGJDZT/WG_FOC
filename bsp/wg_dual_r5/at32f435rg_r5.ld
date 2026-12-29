/*
 * at32f435rg_r5.ld - WG Dual FOC R5 (AT32F435RGT7: 1024 KB Flash + 384 KB SRAM) GNU 链接脚本
 *
 * Flash 分区规划（严格与 bsp_wg_dual_r5_flash.h 宏定义对齐，防止 IAP 或链接覆盖参数区）：
 *  - BOOT     : 0x08000000 .. 0x08007FFF ( 32 KB) - 串口/RS-485 0x08 IAP Bootloader 预留区
 *  - FLASH    : 0x08008000 .. 0x080FBFFF (976 KB) - WG Dual FOC R5 主应用固件区（含中断向量表）
 *  - NV_PARAM : 0x080FC000 .. 0x080FFFFF ( 16 KB) - 双轴独立 A/B 乒乓参数区（NOLOAD，不可写入代码）
 *      * 轴 A Slot 0 : 0x080FC000 (4 KB)
 *      * 轴 A Slot 1 : 0x080FD000 (4 KB)
 *      * 轴 B Slot 0 : 0x080FE000 (4 KB)
 *      * 轴 B Slot 1 : 0x080FF000 (4 KB)
 *
 * SRAM 分区规划：
 *  - RAM      : 0x20000000 .. 0x2005FFFF (384 KB) - 零堆 (_Min_Heap_Size = 0)，8 KB 主栈
 */

ENTRY(Reset_Handler)

_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Heap_Size = 0x0;     /* WG_FOC 固件严禁动态分配 malloc */
_Min_Stack_Size = 0x2000; /* 8 KB 中断与主循环栈空间 */

MEMORY
{
  BOOT     (rx)  : ORIGIN = 0x08000000, LENGTH = 32K
  FLASH    (rx)  : ORIGIN = 0x08008000, LENGTH = 976K
  NV_PARAM (r)   : ORIGIN = 0x080FC000, LENGTH = 16K
  RAM      (xrw) : ORIGIN = 0x20000000, LENGTH = 384K
}

SECTIONS
{
  /* 中断向量表置于 APP 起始地址 0x08008000（进入 main 后需同步配置 SCB->VTOR = 0x08008000） */
  .isr_vector :
  {
    . = ALIGN(512);
    __app_flash_start = .;
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } >FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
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

  .preinit_array :
  {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } >FLASH

  .init_array :
  {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } >FLASH

  .fini_array :
  {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } >FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  .bss :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  /* 显式保留末尾 16 KB 双轴掉电参数区，确保代码与只读表永不越界覆盖 */
  .nv_param_reserved (NOLOAD) :
  {
    __nv_param_start = ORIGIN(NV_PARAM);
    . = . + LENGTH(NV_PARAM);
    __nv_param_end = .;
  } >NV_PARAM

  /DISCARD/ :
  {
    libc.a (*)
    libm.a (*)
    libgcc.a (*)
  }

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
