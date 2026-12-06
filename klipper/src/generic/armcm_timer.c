// Timer based on ARM Cortex-M3/M4 SysTick and DWT logic
//
// Copyright (C) 2017-2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_CLOCK_FREQ
#include "armcm_boot.h" // DECL_ARMCM_IRQ
#include "board/internal.h" // SysTick
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_from_us
#include "command.h" // shutdown
#include "sched.h" // sched_timer_dispatch
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // box_fault_late_resched
#endif
#line 14

// Tell the host the MCU clock frequency through the command dictionary.
DECL_CONSTANT("CLOCK_FREQ", CONFIG_CLOCK_FREQ);

// Return the number of clock ticks for a given number of microseconds
uint32_t
timer_from_us(uint32_t us)
{
    return us * (CONFIG_CLOCK_FREQ / 1000000);
}

// Return true if time1 is before time2.  Always use this function to
// compare times as regular C comparisons can fail if the counter
// rolls over.
uint8_t
timer_is_before(uint32_t time1, uint32_t time2)
{
    return (int32_t)(time1 - time2) < 0;
}

// Program SysTick so its next interrupt fires value ticks from now: write
// LOAD, write VAL to 0 (which reloads the counter from LOAD), then set
// LOAD back to 0 so the counter stops after that one expiry.
// Set the next irq time
static void
timer_set_diff(uint32_t value)
{
    SysTick->LOAD = value;
    SysTick->VAL = 0;
    SysTick->LOAD = 0;
}

// The time base is the DWT cycle counter CYCCNT (32bit, counts CPU clock
// cycles), so ticks equal CPU clock cycles.
// Return the current time (in absolute clock ticks).
uint32_t
timer_read_time(void)
{
    return DWT->CYCCNT;
}

// Make SysTick fire immediately: LOAD and VAL are set to 0 and the SysTick
// exception is set pending in SCB->ICSR (PENDSTSET).
// Activate timer dispatch as soon as possible
void
timer_kick(void)
{
    SysTick->LOAD = 0;
    SysTick->VAL = 0;
    SCB->ICSR = SCB_ICSR_PENDSTSET_Msk;
}

// Busy-wait for usecs microseconds using the cycle counter.  If trace
// (DEMCR TRCENA) is not yet on, enable it and the DWT cycle counter first,
// so it does not depend on timer_init() having run.
// Implement simple early-boot delay mechanism
void
udelay(uint32_t usecs)
{
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }

    uint32_t end = timer_read_time() + timer_from_us(usecs);
    while (timer_is_before(timer_read_time(), end))
        ;
}

// Timer callback for wrap_timer: moves its waketime forward by 0xffffff
// ticks and asks the scheduler to reschedule it (SF_RESCHEDULE).
// Dummy timer to avoid scheduling a SysTick irq greater than 0xffffff
static uint_fast8_t
timer_wrap_event(struct timer *t)
{
    t->waketime += 0xffffff;
    return SF_RESCHEDULE;
}
// Recurring timer that wakes every 0xffffff ticks (the largest SysTick
// reload value), so the next-timer delay passed to SysTick never exceeds
// the counter width.
static struct timer wrap_timer = {
    .func = timer_wrap_event,
    .waketime = 0xffffff,
};
// Start the wrap timer when needed.  When 100000 us fits in 24 bits the
// scheduler already limits the delay and nothing is done.  Called from
// timer_init() and registered as a shutdown handler (DECL_SHUTDOWN) so the
// timer is added again after a shutdown.
void
timer_reset(void)
{
    if (timer_from_us(100000) <= 0xffffff)
        // Timer in sched.c already ensures SysTick wont overflow
        return;
    sched_add_timer(&wrap_timer);
}
DECL_SHUTDOWN(timer_reset);

// Initialize the timer: enable DWT and its cycle counter and clear it, add
// the wrap timer if needed, then (with interrupts saved/disabled) set the
// SysTick priority to 2, enable SysTick with core clock source and
// interrupt, and kick it to dispatch the first timers.  Registered with
// DECL_INIT.
void
timer_init(void)
{
    // Enable Debug Watchpoint and Trace (DWT) for its 32bit timer
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT = 0;

    // Schedule a recurring timer on fast cpus
    timer_reset();

    // Enable SysTick
    irqstatus_t flag = irq_save();
    NVIC_SetPriority(SysTick_IRQn, 2);
    SysTick->CTRL = (SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk
                     | SysTick_CTRL_ENABLE_Msk);
    timer_kick();
    irq_restore(flag);
}
DECL_INIT(timer_init);

// timer_repeat_until: time up to which the dispatch loop does not run
// its "too many repeat timers" check again.
// TIMER_IDLE_REPEAT_TICKS: repeat window (500 us) used when no task is busy.
// TIMER_REPEAT_TICKS: repeat window (100 us) used when tasks are busy.
static uint32_t timer_repeat_until;
#define TIMER_IDLE_REPEAT_TICKS timer_from_us(500)
#define TIMER_REPEAT_TICKS timer_from_us(100)

// TIMER_MIN_TRY_TICKS: if the next timer is further than 2 us away the loop
// returns and lets SysTick wait for it.
// TIMER_DEFER_REPEAT_TICKS: delay (5 us) returned when tasks are busy so
// they get to run.
#define TIMER_MIN_TRY_TICKS timer_from_us(2)
#define TIMER_DEFER_REPEAT_TICKS timer_from_us(5)

// Run software timers until the next one is far enough away.  Returns the
// number of ticks until the next timer, to be loaded into SysTick.  Called
// by SysTick_Handler with interrupts disabled; it enables them while
// waiting for a timer that is due within the next few ticks.
// Invoke timers
static uint32_t
timer_dispatch_many(void)
{
    uint32_t tru = timer_repeat_until;
    for (;;) {
        // Run the next software timer
        uint32_t next = sched_timer_dispatch();

        uint32_t now = timer_read_time();
        int32_t diff = next - now;
        if (diff > (int32_t)TIMER_MIN_TRY_TICKS)
            // Schedule next timer normally.
            return diff;

        if (unlikely(timer_is_before(tru, now))) {
            // Check if there are too many repeat timers
            //
            // QIDI MODIFICATION, recovered from the Box image at 0x0800dad0
            // (the SysTick handler, into which timer_dispatch_many(),
            // timer_set_diff() and sched_timer_dispatch() are all inlined).
            // Upstream shuts down here when the timer that just ran is more
            // than 1000 us in the past:
            //
            //     if (diff < (int32_t)(-timer_from_us(1000)))
            //         try_shutdown("Rescheduled timer in the past");
            //
            // The firmware has no such check ("Rescheduled timer in the
            // past" is not among the 47 static_string_id shutdown strings).
            // The surrounding logic is as upstream and was read at:
            //
            //   0x0800dae8  r2 = next - CYCCNT; "cmp r2, #168" / "bgt" is
            //               the diff > TIMER_MIN_TRY_TICKS (2 us = 168
            //               ticks) test; return path 0x0800db7a is
            //               timer_set_diff (SysTick LOAD = diff, VAL = 0,
            //               LOAD = 0, offsets 0x14 / 0x18 / 0x14 of
            //               0xe000e000)
            //   0x0800daf2  timer_is_before(tru, now), from "sub.w r0, r9,
            //               r3; cmp r0, #0; blt 0x0800dbbc"
            //   0x0800dbbc  ldrsb tasks_status; "bge 0x0800dbdc" is
            //               sched_tasks_busy(): busy sets timer_repeat_until
            //               = now + 8400 (TIMER_REPEAT_TICKS, 100 us) and
            //               returns 420 (TIMER_DEFER_REPEAT_TICKS, 5 us);
            //               idle sets tru = timer_repeat_until = now + 42000
            //               (TIMER_IDLE_REPEAT_TICKS, 500 us), 0x0800dbc4
            //   0x0800dafa  irq_enable, spin while diff > 0, irq_disable
            //
            // Between 0x0800dbbc and 0x0800dbc4 there is no comparison of
            // diff against -84000 and no call to the shutdown routine.
            //
            // DEFECT (0x0800dbbc): a timer reschedule that has fallen more
            // than 1000 us behind is no longer reported.  The handler keeps
            // re-running the late timer (with the repeat limits above)
            // instead of telling the host, so a firmware that is overloaded
            // or a host that schedules too densely degrades silently.
            //
            // Note for anyone looking for the "now + 0xaf" clamp that the
            // 0x0800dad0 function also contains: it is not part of this file.
            // It is the inlined stepper_event_edge() (0x0800db1c..0x0800db3e)
            // and is documented in src/stepper.c.
#if CONFIG_QIDI_BOX_FIXES
            // Defect J (DEFECTS.md J; SysTick dispatch, image
            // 0x0800dad0, missing test at 0x0800dbbc): still no shutdown, the
            // late timer keeps running.  Fixed: upstream's test,
            // diff < -timer_from_us(1000), now increments late_resched, and
            // the largest lateness is recorded.  SysTick context, interrupts
            // already disabled.
            box_fault_late_resched(diff);
#endif
#line 218
            if (sched_tasks_busy()) {
                timer_repeat_until = now + TIMER_REPEAT_TICKS;
                return TIMER_DEFER_REPEAT_TICKS;
            }
            timer_repeat_until = tru = now + TIMER_IDLE_REPEAT_TICKS;
        }

        // Next timer in the past or near future - wait for it to be ready
        irq_enable();
        while (unlikely(diff > 0))
            diff = next - timer_read_time();
        irq_disable();
    }
}

// SysTick interrupt handler (vector registered below).  With interrupts
// disabled it runs timer_dispatch_many() and programs SysTick with the
// returned delay via timer_set_diff(), then enables interrupts.
// IRQ handler
void __visible __aligned(16) // aligning helps stabilize perf benchmarks
SysTick_Handler(void)
{
    irq_disable();
    uint32_t diff = timer_dispatch_many();
    timer_set_diff(diff);
    irq_enable();
}
DECL_ARMCM_IRQ(SysTick_Handler, SysTick_IRQn);

// Periodic task (DECL_TASK) that moves timer_repeat_until up to the current
// time when it is already in the past, so 32bit comparisons against it do
// not wrap.  Interrupts are off while it updates the variable.
// Make sure timer_repeat_until doesn't wrap 32bit comparisons
void
timer_task(void)
{
    uint32_t now = timer_read_time();
    irq_disable();
    if (timer_is_before(timer_repeat_until, now))
        timer_repeat_until = now;
    irq_enable();
}
DECL_TASK(timer_task);
