/* STM32H743 memory map (RM0433, "Memory map and register boundary addresses"). */
MEMORY
{
  /* Bank 1 alone: the firmware. Bank 2 holds the param store's sectors 5 and 6 (0x081A0000,
     0x081C0000; src/param_store.rs) and sector 7, the board-debug scratch; the H743 reads bank 1
     while it erases or programs bank 2. */
  FLASH : ORIGIN = 0x08000000, LENGTH = 1024K
  /* DTCM: the stack alone, from its top down. An overflow runs off its bottom into reserved
     space and faults at once, instead of overwriting statics. */
  DTCM  : ORIGIN = 0x20000000, LENGTH = 128K
  /* AXI SRAM: statics (.data, .bss, RTIC's resources). The DMA controllers reach it; they
     don't reach DTCM. */
  RAM   : ORIGIN = 0x24000000, LENGTH = 512K
  /* SRAM4 (D3 domain): the only RAM the BDMA reaches, so I2C4's (the magnetometer's) bus
     buffer. */
  SRAM4 : ORIGIN = 0x38000000, LENGTH = 64K
}

/* After .uninit, not .bss: cortex-m-rt zeroes from __sbss to __ebss, and a section inserted
   after .bss pushes __ebss past it, so startup would zero the unmapped gap up to SRAM4 and
   fault before init. NOLOAD: startup neither copies nor zeroes it; its users initialize what
   they read. */
SECTIONS
{
  .sram4 (NOLOAD) : ALIGN(4)
  {
    *(.sram4 .sram4.*);
    . = ALIGN(4);
  } > SRAM4
} INSERT AFTER .uninit;

ASSERT(__ebss <= ORIGIN(RAM) + LENGTH(RAM), "
memory.x: .bss zeroing (__sbss to __ebss) runs past RAM; insert sections after .uninit, not .bss");

ASSERT(__etext + SIZEOF(.data) <= 0x08100000, "
memory.x: the firmware runs past bank 1 into the param store's bank");

_stack_start = ORIGIN(DTCM) + LENGTH(DTCM);
_stack_end = ORIGIN(DTCM);
