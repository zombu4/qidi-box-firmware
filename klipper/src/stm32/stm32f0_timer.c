// STM32F0 timer support
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/armcm_boot.h" // armcm_enable_irq
#include "board/armcm_timer.h" // udelay
#include "board/internal.h" // TIM3
#include "board/io.h" // readl
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "sched.h" // DECL_INIT
#include "command.h" // DECL_SHUTDOWN
#include "board/timer_irq.h" // timer_dispatch_many


/****************************************************************
 * Low level timer code
 ****************************************************************/

// TIMx is the hardware timer driving the scheduler: TIM2 (32 bit) if
// the chip has it, else TIM3 (16 bit). HAVE_TIMER_32BIT selects the code
// paths below.
// Use 32bit TIM2 timer if available (otherwise use 16bit TIM3 timer)
#if defined(TIM2)
  #define TIMx TIM2
  #define TIMx_IRQn TIM2_IRQn
  #define HAVE_TIMER_32BIT 1
#elif defined(TIM3)
  #define TIMx TIM3
  #define TIMx_IRQn TIM3_IRQn
  #define HAVE_TIMER_32BIT 0
#endif

// On stm32g0b0 the TIM3 interrupt is named TIM3_TIM4_IRQn.
// Some chips have slightly different register names
#if CONFIG_MACH_STM32G0B0
  #define TIM3_IRQn TIM3_TIM4_IRQn
#endif

// Return the current timer counter (TIMx->CNT).
static inline uint32_t
timer_get(void)
{
    return TIMx->CNT;
}

// Program the next timer event: argument next is written to compare
// register CCR1 and the status register SR is cleared (clears pending
// flags).
static inline void
timer_set(uint32_t next)
{
    TIMx->CCR1 = next;
    TIMx->SR = 0;
}

// Called by the scheduler when a timer was added that must run soon:
// schedules the next hardware event 50 ticks from now.
// Activate timer dispatch as soon as possible
void
timer_kick(void)
{
    timer_set(timer_get() + 50);
}


/****************************************************************
 * 16bit hardware timer to 32bit conversion
 ****************************************************************/

// Software extension of a 16 bit counter to 32 bits; used only when
// HAVE_TIMER_32BIT is 0. Updated by timer_event().
// High bits of timer (top 17 bits)
static uint32_t timer_high;

// Called by the scheduler and other code. With a 32 bit timer returns
// the counter directly. Otherwise combines timer_high with the 16 bit
// counter. Forced inline.
// Return the current time (in absolute clock ticks).
uint32_t __always_inline
timer_read_time(void)
{
    if (HAVE_TIMER_32BIT)
        return timer_get();
    uint32_t th = readl(&timer_high);
    uint32_t cur = timer_get();
    // Combine timer_high (high 17 bits) and current time (low 16
    // bits) using method that handles rollovers correctly.
    return (th ^ cur) + (th & 0xffff);
}

// Scheduler timer callback (argument t is wrap_timer): adds 0x8000 to
// timer_high, sets the next wake time 0x8000 ticks later and returns
// SF_RESCHEDULE so it runs again.
// Update timer_high every 0x8000 clock ticks
static uint_fast8_t
timer_event(struct timer *t)
{
    timer_high += 0x8000;
    t->waketime = timer_high + 0x8000;
    return SF_RESCHEDULE;
}
// Timer that keeps timer_high up to date; first wake time is 0x8000.
static struct timer wrap_timer = {
    .func = timer_event,
    .waketime = 0x8000,
};

// Register wrap_timer with the scheduler when a 16 bit timer is used.
// Called by timer_init() and as a DECL_SHUTDOWN hook.
void
timer_reset(void)
{
    if (!HAVE_TIMER_32BIT)
        sched_add_timer(&wrap_timer);
}
DECL_SHUTDOWN(timer_reset);


/****************************************************************
 * Setup and irqs
 ****************************************************************/

// Hardware timer interrupt (installed by timer_init()). Disables
// interrupts, runs all due software timers with timer_dispatch_many(),
// programs the next event with timer_set() and re-enables interrupts.
// Aligned to 16 bytes.
// Hardware timer IRQ handler - dispatch software timers
void __aligned(16)
TIMx_IRQHandler(void)
{
    irq_disable();
    uint32_t next = timer_dispatch_many();
    timer_set(next);
    irq_enable();
}

// Initialize the timer (DECL_INIT hook). With interrupts saved off:
// enables the TIMx clock, clears CNT, enables the compare 1 interrupt
// (DIER) and output (CCER), installs the handler at priority 2, queues
// the first event, registers the wrap timer and starts the counter
// (CR1 CEN).
void
timer_init(void)
{
    irqstatus_t flag = irq_save();
    enable_pclock((uint32_t)TIMx);
    TIMx->CNT = 0;
    TIMx->DIER = TIM_DIER_CC1IE;
    TIMx->CCER = TIM_CCER_CC1E;
    armcm_enable_irq(TIMx_IRQHandler, TIMx_IRQn, 2);
    timer_kick();
    timer_reset();
    TIMx->CR1 = TIM_CR1_CEN;
    irq_restore(flag);
}
DECL_INIT(timer_init);
