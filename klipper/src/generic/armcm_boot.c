// ARM Cortex-M vector table and initial bootup handling
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "armcm_boot.h" // DECL_ARMCM_IRQ
#include "autoconf.h" // CONFIG_MCU
#include "board/internal.h" // SysTick
#include "command.h" // DECL_CONSTANT_STR
#include "misc.h" // dynmem_start

// DECL_CONSTANT_STR publishes the "MCU" name to the host in the
// command dictionary; the value comes from CONFIG_MCU.
// Export MCU type
DECL_CONSTANT_STR("MCU", CONFIG_MCU);

// The symbols below are defined by armcm_link.lds.S.  They are addresses,
// not variables: only their addresses (&_symbol) are used.
//   _data_start/_data_end: RAM range of the initialized .data section
//   _data_flash:           flash address holding the .data initial values
//   _bss_start/_bss_end:   RAM range of the zero-initialized .bss section
//   _stack_start/_stack_end: lowest and highest address of the stack area
// Symbols created by armcm_link.lds.S linker script
extern uint32_t _data_start, _data_end, _data_flash;
extern uint32_t _bss_start, _bss_end, _stack_start;
extern uint32_t _stack_end;

/****************************************************************
 * Basic interrupt handlers
 ****************************************************************/

// Fill n bytes at s with the word value c, one 32bit word at a time.  n
// must be a multiple of 4 and s word aligned.  The pointer is volatile so
// the compiler keeps the stores and does not turn the loop into a call to
// the C library memset.  Used by reset_handler_stage_two() for .bss.
// Inlined version of memset (to avoid function calls during intial boot code)
static void __always_inline
boot_memset(void *s, int c, size_t n)
{
    volatile uint32_t *p = s;
    while (n) {
        *p++ = c;
        n -= sizeof(*p);
    }
}

// Copy n bytes from src to dest one 32bit word at a time.  n must be a
// multiple of 4 and both pointers word aligned.  The destination is
// volatile so the compiler keeps the stores and does not turn the loop
// into a call to the C library memcpy.  Used for the .data copy.
// Inlined version of memcpy (to avoid function calls during intial boot code)
static void __always_inline
boot_memcpy(void *dest, const void *src, size_t n)
{
    const uint32_t *s = src;
    volatile uint32_t *d = dest;
    while (n) {
        *d++ = *s++;
        n -= sizeof(*d);
    }
}

// Second stage of reset handling.  Runs on the stack set up by
// ResetHandler().  It puts the NVIC, SysTick and the system exception
// priorities into their reset state, enables interrupts, copies .data
// from flash to RAM, clears .bss and then calls the board's armcm_main().
// Takes no arguments and never returns.  It is placed in its own section
// (.text.armcm_boot.stage_two) so it can be located by name.
// Main initialization code (called from ResetHandler below)
static void __noreturn __section(".text.armcm_boot.stage_two")
reset_handler_stage_two(void)
{
    int i;

    // ICER[i] disables every interrupt of NVIC register bank i; ICPR[i]
    // clears the pending state of each of them.  __DSB() orders the two
    // writes.
    // Clear all enabled user interrupts and user pending interrupts
    for (i = 0; i < ARRAY_SIZE(NVIC->ICER); i++) {
        NVIC->ICER[i] = 0xFFFFFFFF;
        __DSB();
        NVIC->ICPR[i] = 0xFFFFFFFF;
    }

    // Write 0 to every NVIC interrupt priority register (IP) entry.
    // Reset all user interrupt priorities
    for (i = 0; i < ARRAY_SIZE(NVIC->IP); i++)
        NVIC->IP[i] = 0;

    // Stop SysTick: CTRL keeps only CLKSOURCE, so ENABLE and TICKINT are 0.
    // Disable SysTick interrupt
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk;
    __DSB();

    // Write the PENDSVCLR and PENDSTCLR bits of SCB->ICSR.
    // Clear pending pendsv and systick interrupts
    SCB->ICSR = SCB_ICSR_PENDSVCLR_Msk | SCB_ICSR_PENDSTCLR_Msk;

    // Write 0 to every system handler priority register (SHPR on Cortex-M7
    // and later, SHP on the other cores).
    // Reset all system interrupt priorities
#if __CORTEX_M >= 7
    for (i = 0; i < ARRAY_SIZE(SCB->SHPR); i++)
        SCB->SHPR[i] = 0;
#else
    for (i = 0; i < ARRAY_SIZE(SCB->SHP); i++)
        SCB->SHP[i] = 0;
#endif

    // Complete the register writes above (data and instruction barriers),
    // then unmask interrupts (the ResetHandler masked them).
    __DSB();
    __ISB();
    __enable_irq();

    // _data_end - _data_start counts 32bit words, so multiply by 4 for the
    // byte count passed to boot_memcpy.
    // Copy global variables from flash to ram
    uint32_t count = (&_data_end - &_data_start) * 4;
    boot_memcpy(&_data_start, &_data_flash, count);

    // Zero the whole .bss range (word count times 4 gives bytes).
    // Clear the bss segment
    boot_memset(&_bss_start, 0, (&_bss_end - &_bss_start) * 4);

    // Compiler barrier so the init stores above are not moved past this point.
    barrier();

    // Initializing the C library isn't needed...
    //__libc_init_array();

    // Run the main board specific code
    armcm_main();

    // Not reached in normal operation; spin forever if it does return.
    // The armcm_main() call should not return
    for (;;)
        ;
}

// Called by the processor through the vector table entry registered below
// (DECL_ARMCM_IRQ with vector number -15, the reset vector).  It masks
// interrupts, then loads sp with _stack_end and branches to
// reset_handler_stage_two() in one asm statement, so no compiler-generated
// stack use happens before the stack pointer is set.  Takes no arguments
// and does not return.
// Initial code entry point - invoked by the processor after a reset
// Reset interrupts and stack to take control from bootloaders
void __section(".text.armcm_boot.stage_one")
ResetHandler(void)
{
    __disable_irq();

    // Explicitly load the stack pointer, jump to stage two
    asm volatile("mov sp, %0\n bx %1"
                 : : "r"(&_stack_end), "r"(reset_handler_stage_two));
}
DECL_ARMCM_IRQ(ResetHandler, -15);

// Handler for every interrupt vector with no handler of its own.  Takes no
// arguments, never returns: it spins forever.
// Code called for any undefined interrupts
void
DefaultHandler(void)
{
    for (;;)
        ;
}


/****************************************************************
 * Dynamic memory range
 ****************************************************************/

// Start of the free RAM region for dynamic allocation: the first address
// after .bss (_bss_end).  Returns that address; no arguments.
// Return the start of memory available for dynamic allocations
void *
dynmem_start(void)
{
    return &_bss_end;
}

// End of the free RAM region for dynamic allocation: the bottom of the
// stack area (_stack_start).  Returns that address; no arguments.
// Return the end of memory available for dynamic allocations
void *
dynmem_end(void)
{
    return &_stack_start;
}
