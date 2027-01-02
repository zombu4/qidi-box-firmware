// Basic scheduling functions and startup/shutdown code.
//
// Copyright (C) 2016-2021  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <setjmp.h> // setjmp
#include "autoconf.h" // CONFIG_*
#include "basecmd.h" // stats_update
#include "board/io.h" // readb
#include "board/irq.h" // irq_save
#include "board/misc.h" // timer_from_us
#include "board/pgm.h" // READP
#include "command.h" // shutdown
#include "sched.h" // sched_check_periodic
#include "stepper.h" // stepper_event
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // box_fault_late_timer
#endif
#line 17

// Three internal timers: the periodic timer (always on the list), the
// sentinel timer (always last) and the deleted timer (stand-in for a removed
// list head).
static struct timer periodic_timer, sentinel_timer, deleted_timer;

// Scheduler state. timer_list: the next timer to run (head of the list).
// last_insert: position hint for the next insertion. tasks_status: TS_*
// value. shutdown_status: 0 running, 2 shutdown handlers executing, 1 shut
// down. shutdown_reason: id of the reason of the shutdown.
static struct {
    struct timer *timer_list, *last_insert;
    int8_t tasks_status;
    uint8_t shutdown_status, shutdown_reason;
} SchedStatus = {.timer_list = &periodic_timer, .last_insert = &periodic_timer};


/****************************************************************
 * Timers
 ****************************************************************/

// Timer that wakes the tasks every 100000 microseconds and moves the
// sentinel timer, as described below.
// The periodic_timer simplifies the timer code by ensuring there is
// always a timer on the timer list and that there is always a timer
// not far in the future.
static uint_fast8_t
periodic_event(struct timer *t)
{
    // Make sure the stats task runs periodically
    sched_wake_tasks();
    // Reschedule timer
    periodic_timer.waketime += timer_from_us(100000);
    sentinel_timer.waketime = periodic_timer.waketime + 0x80000000;
    return SF_RESCHEDULE;
}

static struct timer periodic_timer = {
    .func = periodic_event,
    .next = &sentinel_timer,
};

// Timer that sits at the end of the list; its handler shuts down with
// "sentinel timer called" if it is ever run.
// The sentinel timer is always the last timer on timer_list - its
// presence allows the code to avoid checking for NULL while
// traversing timer_list.  Since sentinel_timer.waketime is always
// equal to (periodic_timer.waketime + 0x80000000) any added timer
// must always have a waketime less than one of these two timers.
static uint_fast8_t
sentinel_event(struct timer *t)
{
    shutdown("sentinel timer called");
}

static struct timer sentinel_timer = {
    .func = sentinel_event,
    .waketime = 0x80000000,
};

// Inserts timer t into the list at the position of its waketime, searching
// forward from pos. The list is ordered by waketime.
// Find position for a timer in timer_list and insert it
static void __always_inline
insert_timer(struct timer *pos, struct timer *t, uint32_t waketime)
{
    struct timer *prev;
    for (;;) {
        prev = pos;
        if (CONFIG_MACH_AVR)
            // micro optimization for AVR - reduces register pressure
            asm("" : "+r"(prev));
        pos = pos->next;
        if (timer_is_before(waketime, pos->waketime))
            break;
    }
    t->next = pos;
    prev->next = t;
}

// Adds the timer add to the list at its waketime, with interrupts saved.
// If it becomes the first timer, the hardware timer is kicked so that it
// wakes at the new time. See below for how a waketime that is already past
// is treated.
// Schedule a function call at a supplied time.
//
// QIDI MODIFICATION, recovered from the Box image at 0x08008240.  Upstream
// shuts the MCU down with "Timer too close" when a timer that belongs before
// every other timer is already in the past:
//
//     if (timer_is_before(waketime, timer_read_time()))
//         try_shutdown("Timer too close");
//
// The firmware has no such check ("Timer too close" is not among the 47
// static_string_id shutdown strings of the dictionary).  Instead it clamps the
// caller's timer, before the list is looked at, so the clamp covers both the
// "before all other timers" case and the insert_timer() case.  The image:
//
//   08008242  ldr  r2, [r0, #8]       ; r2 = add->waketime
//   08008244  mrs  lr, PRIMASK        ; irq_save
//   08008248  cpsid i
//   0800824a  ldr  r1, [pc, #92]      ; 0x080082a8 = 0xe0001000, the DWT base
//   0800824e  ldr  r5, [r1, #4]       ; r5 = DWT->CYCCNT (timer_read_time)
//   08008252  subs r2, r2, r5         ; r2 = waketime - now
//   08008254  cmp  r2, #2
//   08008256  itett mi
//   08008258  ldrmi r1, [r1, #4]      ; r1 = DWT->CYCCNT, read a second time
//   0800825a  ldrpl r1, [r0, #8]      ; else r1 = add->waketime unchanged
//   0800825c  addmi r1, #2            ; r1 = CYCCNT + 2
//   0800825e  strmi r1, [r0, #8]      ; add->waketime = r1
//   08008260  ldr  r2, [r3, #8]       ; compare r1 with timer_list->waketime
//
// So when bit 31 of (waketime - now - 2) is set, which is exactly
// timer_is_before(waketime, now + 2), the caller's own struct timer gets
// waketime = DWT->CYCCNT + 2, where CYCCNT is read a second time and is
// therefore a few cycles later than the "now" used for the test.  Every later
// comparison in the function uses this clamped value; the list itself is not
// modified by the clamp.  The path at 0x08008280 that makes the timer the
// list head (timer_kick) contains no timer_read_time() comparison and no
// try_shutdown call.  As upstream, add->waketime is loaded (0x08008242)
// before irq_save (0x08008244).
//
// DEFECT (0x08008254): a timer that is late is no longer reported.  Upstream
// turns "the host scheduled something in the past" into a shutdown the host
// sees; here the timer silently runs about 2 ticks (24 ns at 84 MHz) from
// now, so the host is never told that its schedule was missed, and any
// stepper or pin event meant for an earlier time is shifted instead of
// failing.
void
sched_add_timer(struct timer *add)
{
    uint32_t waketime = add->waketime;
    irqstatus_t flag = irq_save();
    struct timer *tl = SchedStatus.timer_list;
#if CONFIG_QIDI_BOX_FIXES
    // Defect J (DEFECTS.md J; sched_add_timer, image
    // 0x08008240, clamp at 0x08008254): the clamp stays, so a late timer
    // still runs and no step is lost.  Fixed: the lateness (now - waketime)
    // is recorded; its maximum always, the late_timer counter only above
    // LATE_TICKS (100 us).
    uint32_t now = timer_read_time();
    if (timer_is_before(waketime, now + 2)) {
        box_fault_late_timer(now - waketime);
        add->waketime = timer_read_time() + 2;
    }
#else
#line 151
    if (timer_is_before(waketime, timer_read_time() + 2))
        add->waketime = timer_read_time() + 2;
#endif
#line 153
    // QIDI MODIFICATION (0x0800825a ldrpl r1, [r0, #8]): when no clamp is
    // made, the value used from here on is read from add->waketime again
    // after irq_save, so the source takes waketime from the struct here.
    waketime = add->waketime;
    if (unlikely(timer_is_before(waketime, tl->waketime))) {
        // This timer is before all other scheduled timers
        if (tl == &deleted_timer)
            add->next = deleted_timer.next;
        else
            add->next = tl;
        deleted_timer.waketime = waketime;
        deleted_timer.next = add;
        SchedStatus.timer_list = &deleted_timer;
        timer_kick();
    } else {
        insert_timer(tl, add, waketime);
    }
    irq_restore(flag);
}

// Handler of the deleted timer: does nothing and removes itself.
// The deleted timer is used when deleting an active timer.
static uint_fast8_t
deleted_event(struct timer *t)
{
    return SF_DONE;
}

// The deleted timer is the list head stand-in used by sched_del_timer and
// sched_add_timer.
static struct timer deleted_timer = {
    .func = deleted_event,
};

// Removes del from the list if it is there, with interrupts saved. If del is
// the next timer to run, the deleted timer takes its place so the hardware
// timer need not be changed.
// Remove a timer that may be live.
void
sched_del_timer(struct timer *del)
{
    irqstatus_t flag = irq_save();
    if (SchedStatus.timer_list == del) {
        // Deleting the next active timer - replace with deleted_timer
        deleted_timer.waketime = del->waketime;
        deleted_timer.next = del->next;
        SchedStatus.timer_list = &deleted_timer;
    } else {
        // Find and remove from timer list (if present)
        struct timer *pos;
        for (pos = SchedStatus.timer_list; pos->next; pos = pos->next) {
            if (pos->next == del) {
                pos->next = del->next;
                break;
            }
        }
    }
    if (SchedStatus.last_insert == del)
        SchedStatus.last_insert = &periodic_timer;
    irq_restore(flag);
}

// Runs the timer at the head of the list and returns the waketime of the
// next timer to run. With CONFIG_INLINE_STEPPER_HACK a timer without a
// function is run by stepper_event. If the handler returns SF_DONE the timer
// is removed; otherwise, if its new waketime is no longer first, it is moved
// to its place in the list.
// Invoke the next timer - called from board hardware irq code.
unsigned int
sched_timer_dispatch(void)
{
    // Invoke timer callback
    struct timer *t = SchedStatus.timer_list;
    uint_fast8_t res;
    uint32_t updated_waketime;
    if (CONFIG_INLINE_STEPPER_HACK && likely(!t->func)) {
        res = stepper_event(t);
        updated_waketime = t->waketime;
    } else {
        res = t->func(t);
        updated_waketime = t->waketime;
    }

    // Update timer_list (rescheduling current timer if necessary)
    unsigned int next_waketime = updated_waketime;
    if (unlikely(res == SF_DONE)) {
        next_waketime = t->next->waketime;
        SchedStatus.timer_list = t->next;
        if (SchedStatus.last_insert == t)
            SchedStatus.last_insert = t->next;
    } else if (!timer_is_before(updated_waketime, t->next->waketime)) {
        next_waketime = t->next->waketime;
        SchedStatus.timer_list = t->next;
        struct timer *pos = SchedStatus.last_insert;
        if (timer_is_before(updated_waketime, pos->waketime))
            pos = SchedStatus.timer_list;
        insert_timer(pos, t, updated_waketime);
        SchedStatus.last_insert = t;
    }

    return next_waketime;
}

// Removes all user timers, leaving only the periodic and sentinel timers,
// and kicks the hardware timer.
// Remove all user timers
void
sched_timer_reset(void)
{
    SchedStatus.timer_list = &deleted_timer;
    deleted_timer.waketime = periodic_timer.waketime;
    deleted_timer.next = SchedStatus.last_insert = &periodic_timer;
    periodic_timer.next = &sentinel_timer;
    timer_kick();
}


/****************************************************************
 * Tasks
 ****************************************************************/

// Values of SchedStatus.tasks_status: idle (sleeping), requested (tasks must
// run) and running.
#define TS_IDLE      -1
#define TS_REQUESTED 0
#define TS_RUNNING   1

// Requests a pass over all tasks.
// Note that at least one task is ready to run
void
sched_wake_tasks(void)
{
    SchedStatus.tasks_status = TS_REQUESTED;
}

// Returns non-zero if a pass over the tasks is requested or running.
// Check if tasks need to be run
uint8_t
sched_tasks_busy(void)
{
    return SchedStatus.tasks_status >= TS_REQUESTED;
}

// Requests a pass over the tasks and flags the task owning w as ready.
// Note that a task is ready to run
void
sched_wake_task(struct task_wake *w)
{
    sched_wake_tasks();
    writeb(&w->wake, 1);
}

// Returns 1 and clears the flag if the task flagged by sched_wake_task is
// ready, otherwise 0. Called at the top of each task function.
// Check if a task is ready to run (as indicated by sched_wake_task)
uint8_t
sched_check_wake(struct task_wake *w)
{
    if (!readb(&w->wake))
        return 0;
    writeb(&w->wake, 0);
    return 1;
}

// Main loop. When no pass is requested it sleeps (interrupts still run
// timers) until one is; then it runs every task function declared with
// DECL_TASK and updates the load statistics with stats_update. Never returns.
// Main task dispatch loop
static void
run_tasks(void)
{
    uint32_t start = timer_read_time();
    for (;;) {
        // Check if can sleep
        irq_poll();
        if (SchedStatus.tasks_status != TS_REQUESTED) {
            start -= timer_read_time();
            irq_disable();
            if (SchedStatus.tasks_status != TS_REQUESTED) {
                // Sleep processor (only run timers) until tasks woken
                SchedStatus.tasks_status = TS_IDLE;
                do {
                    irq_wait();
                } while (SchedStatus.tasks_status != TS_REQUESTED);
            }
            irq_enable();
            start += timer_read_time();
        }
        SchedStatus.tasks_status = TS_RUNNING;

        // Run all tasks
        extern void ctr_run_taskfuncs(void);
        ctr_run_taskfuncs();

        // Update statistics
        uint32_t cur = timer_read_time();
        stats_update(start, cur);
        start = cur;
    }
}


/****************************************************************
 * Shutdown processing
 ****************************************************************/

// Returns non-zero if the machine is in the emergency stop state.
// Return true if the machine is in an emergency stop state
uint8_t
sched_is_shutdown(void)
{
    return !!SchedStatus.shutdown_status;
}

// Leaves the shutdown state. Shuts down with "Shutdown cleared when not
// shutdown" if not shut down. Does nothing while the shutdown handlers are
// still running.
// Transition out of shutdown state
void
sched_clear_shutdown(void)
{
    if (!SchedStatus.shutdown_status)
        shutdown("Shutdown cleared when not shutdown");
    if (SchedStatus.shutdown_status == 2)
        // Ignore attempt to clear shutdown if still processing shutdown
        return;
    SchedStatus.shutdown_status = 0;
}

// Called after a shutdown request: disables interrupts, records the reason
// if none is recorded, removes all timers, runs every shutdown function
// declared with DECL_SHUTDOWN, sets the shut down state and sends
// "shutdown" with the clock and the reason id.
// Invoke all shutdown functions (as declared by DECL_SHUTDOWN)
static void
run_shutdown(int reason)
{
    irq_disable();
    uint32_t cur = timer_read_time();
    if (!SchedStatus.shutdown_status)
        SchedStatus.shutdown_reason = reason;
    SchedStatus.shutdown_status = 2;
    sched_timer_reset();
    extern void ctr_run_shutdownfuncs(void);
    ctr_run_shutdownfuncs();
    SchedStatus.shutdown_status = 1;
    irq_enable();

    sendf("shutdown clock=%u static_string_id=%hu", cur
          , SchedStatus.shutdown_reason);
}

// Sends "is_shutdown" with the reason id of the last shutdown. Used when a
// command is refused because of the shutdown state.
// Report the last shutdown reason code
void
sched_report_shutdown(void)
{
    sendf("is_shutdown static_string_id=%hu", SchedStatus.shutdown_reason);
}

// Shuts down with the given reason unless a shutdown is already under way.
// Shutdown the machine if not already in the process of shutting down
void __always_inline
sched_try_shutdown(uint_fast8_t reason)
{
    if (!SchedStatus.shutdown_status)
        sched_shutdown(reason);
}

// Jump target for sched_shutdown, set in sched_main.
static jmp_buf shutdown_jmp;

// Shuts down at once: disables interrupts and jumps back to sched_main with
// the reason, which runs the shutdown handlers. Does not return.
// Force the machine to immediately run the shutdown handlers
void
sched_shutdown(uint_fast8_t reason)
{
    irq_disable();
    longjmp(shutdown_jmp, reason);
}


/****************************************************************
 * Startup
 ****************************************************************/

// Program entry of the scheduler: runs every init function declared with
// DECL_INIT, sends "starting", sets the jump target for shutdowns (a jump
// back runs the shutdown handlers) and then runs the task loop. Does not
// return.
// Main loop of program
void
sched_main(void)
{
    extern void ctr_run_initfuncs(void);
    ctr_run_initfuncs();

    sendf("starting");

    irq_disable();
    int ret = setjmp(shutdown_jmp);
    if (ret)
        run_shutdown(ret);
    irq_enable();

    run_tasks();
}
