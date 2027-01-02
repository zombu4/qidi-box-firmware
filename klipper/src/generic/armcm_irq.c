// Definitions for irq enable/disable on ARM Cortex-M processors
//
// Copyright (C) 2017-2018  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/internal.h" // __CORTEX_M
#include "irq.h" // irqstatus_t
#include "sched.h" // DECL_SHUTDOWN

// Disable (mask) interrupts: "cpsid i" sets PRIMASK.  The "memory" clobber
// makes it a compiler barrier too.
void
irq_disable(void)
{
    asm volatile("cpsid i" ::: "memory");
}

// Enable (unmask) interrupts: "cpsie i" clears PRIMASK.  Also a compiler
// barrier.
void
irq_enable(void)
{
    asm volatile("cpsie i" ::: "memory");
}

// Disable interrupts and return the previous state.  The PRIMASK value is
// read first and returned as the flag to hand to irq_restore().
irqstatus_t
irq_save(void)
{
    irqstatus_t flag;
    asm volatile("mrs %0, primask" : "=r" (flag) :: "memory");
    irq_disable();
    return flag;
}

// Restore the interrupt state saved by irq_save(): flag is written back to
// PRIMASK.
void
irq_restore(irqstatus_t flag)
{
    asm volatile("msr primask, %0" :: "r" (flag) : "memory");
}

// Briefly enable interrupts, wait for one, and disable them again, so a
// pending interrupt runs.  Cortex-M7 and later use a nop between the enable
// and disable instead of wfi (see the comment in the function); other cores
// use wfi to sleep until an interrupt arrives.
void
irq_wait(void)
{
    if (__CORTEX_M >= 7)
        // Cortex-m7 may disable cpu counter on wfi, so use nop
        asm volatile("cpsie i\n    nop\n    cpsid i\n" ::: "memory");
    else
        asm volatile("cpsie i\n    wfi\n    cpsid i\n" ::: "memory");
}

// Polling hook declared in irq.h.  The body is empty on this architecture.
void
irq_poll(void)
{
}

// Registered as a shutdown handler by the DECL_SHUTDOWN line below.
// It reads the PSR and returns if the low 9 bits (the active exception
// number) are zero.  Otherwise the asm block pushes a PSR value with only
// the T bit set, the address of label 1 and r0-r4/lr onto the stack, then
// executes bx to 0xfffffff9, so execution continues at label 1.
// Clear the active irq if a shutdown happened in an irq handler
void
clear_active_irq(void)
{
    uint32_t psr;
    asm volatile("mrs %0, psr" : "=r" (psr));
    if (!(psr & 0x1ff))
        // Shutdown did not occur in an irq - nothing to do.
        return;
    // Clear active irq status
    psr = 1<<24; // T-bit
    uint32_t temp;
    asm volatile(
        "  push { %1 }\n"
        "  adr %0, 1f\n"
        "  push { %0 }\n"
        "  push { r0, r1, r2, r3, r4, lr }\n"
        "  bx %2\n"
        ".balign 4\n"
        "1:\n"
        : "=&r"(temp) : "r"(psr), "r"(0xfffffff9) : "r12", "cc");
}
DECL_SHUTDOWN(clear_active_irq);
