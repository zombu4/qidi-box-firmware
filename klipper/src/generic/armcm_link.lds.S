// Generic ARM Cortex-M linker script
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

/* The macros named CONFIG_* below come from autoconf.h (build config). */
#include "autoconf.h" // CONFIG_FLASH_APPLICATION_ADDRESS

/* Output is a 32bit little endian ARM ELF file. */
OUTPUT_FORMAT("elf32-littlearm", "elf32-littlearm", "elf32-littlearm")
OUTPUT_ARCH(arm)

/* Two memory regions: rom holds the code and the initial .data values (read
 * and execute) and starts at the application flash address; ram holds
 * data, bss and stack (read, write, execute). */
MEMORY
{
#if CONFIG_QIDI_BOX_FIXES
  /* G5-5 (design v4 item 28): rom ends at the end of flash.  It starts
   * past the bootloader, so its length is the flash size less the
   * bootloader's share (224 KiB here); with LENGTH = CONFIG_FLASH_SIZE an
   * oversize image linked past the end of flash without an error. */
  rom (rx) : ORIGIN = CONFIG_FLASH_APPLICATION_ADDRESS , LENGTH = CONFIG_FLASH_SIZE - (CONFIG_FLASH_APPLICATION_ADDRESS - CONFIG_FLASH_BOOT_ADDRESS)
#else
  rom (rx) : ORIGIN = CONFIG_FLASH_APPLICATION_ADDRESS , LENGTH = CONFIG_FLASH_SIZE
#endif
  ram (rwx) : ORIGIN = CONFIG_RAM_START , LENGTH = CONFIG_RAM_SIZE
}

/* Output sections, in the order they are placed. */
SECTIONS
{
    /* .text (flash): the vector table first (kept even if unreferenced),
     * then code, then read-only data.  _text_vectortable_start/_end bracket
     * the vector table. */
    .text : {
        . = ALIGN(4);
        _text_vectortable_start = .;
        KEEP(*(.vector_table))
        _text_vectortable_end = .;
        *(.text .text.*)
        *(.rodata .rodata*)
    } > rom

    /* _data_flash is the flash address, after .text, where the initial
     * values of .data are stored. */
    . = ALIGN(4);
    _data_flash = .;

/* Optional RAM copy of the vector table: it only reserves space (NOLOAD) of
 * the same size as the flash table. */
#if CONFIG_ARMCM_RAM_VECTORTABLE
    .ram_vectortable (NOLOAD) : {
        _ram_vectortable_start = .;
        . = . + ( _text_vectortable_end - _text_vectortable_start ) ;
        _ram_vectortable_end = .;
    } > ram
#endif

    /* .data: lives in RAM (_data_start.._data_end) but its initial image is
     * stored in flash at _data_flash (AT); the boot code copies it.  RAM
     * functions (.ramfunc) are placed at the start of this section. */
    .data : AT (_data_flash)
    {
        . = ALIGN(4);
        _data_start = .;
        *(.ramfunc .ramfunc.*);
        *(.data .data.*);
        . = ALIGN(4);
        _data_end = .;
    } > ram

    /* .bss: zero-initialized RAM, no flash image (NOLOAD).  The boot code
     * clears _bss_start.._bss_end. */
    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _bss_end = .;
    } > ram

    /* The stack occupies the top CONFIG_STACK_SIZE bytes of RAM.  _stack_start
     * is its lowest address and _stack_end (the end of RAM) the initial stack
     * pointer; the memory between _bss_end and _stack_start is the dynamic
     * memory range. */
    _stack_start = CONFIG_RAM_START + CONFIG_RAM_SIZE - CONFIG_STACK_SIZE ;
    .stack _stack_start (NOLOAD) :
    {
        . = . + CONFIG_STACK_SIZE;
        _stack_end = .;
    } > ram

    /* Sections dropped from the output; reasons are given inside. */
    /DISCARD/ : {
        // The .init/.fini sections are used by __libc_init_array(), but
        // that isn't needed so no need to include them in the binary.
        *(.init)
        *(.fini)
        // Don't include exception tables
        *(.ARM.extab)
        *(.ARM.exidx)
    }
}
