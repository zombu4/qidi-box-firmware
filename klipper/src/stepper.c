// Handling of stepper drivers.
//
// Copyright (C) 2016-2021  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_*
#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // gpio_out_write
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_is_before
#include "command.h" // DECL_COMMAND
#include "sched.h" // struct timer
#include "stepper.h" // stepper_event
#include "trsync.h" // trsync_add_signal
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // box_faults, move_pool_alloc
#endif
#line 16

// Selects which step function variants are built: HAVE_SINGLE_SCHEDULE
// (one timer event per step edge instead of a step and an unstep event),
// HAVE_EDGE_OPTIMIZATION (toggle the step pin on each event) and
// HAVE_AVR_OPTIMIZATION. Which one applies follows from the CONFIG_ options
// tested here.
#if CONFIG_INLINE_STEPPER_HACK && CONFIG_HAVE_STEPPER_BOTH_EDGE
 #define HAVE_SINGLE_SCHEDULE 1
 #define HAVE_EDGE_OPTIMIZATION 1
 #define HAVE_AVR_OPTIMIZATION 0
 DECL_CONSTANT("STEPPER_BOTH_EDGE", 1);
#elif CONFIG_INLINE_STEPPER_HACK && CONFIG_MACH_AVR
 #define HAVE_SINGLE_SCHEDULE 1
 #define HAVE_EDGE_OPTIMIZATION 0
 #define HAVE_AVR_OPTIMIZATION 1
#else
 #define HAVE_SINGLE_SCHEDULE 0
 #define HAVE_EDGE_OPTIMIZATION 0
 #define HAVE_AVR_OPTIMIZATION 0
#endif

// One queued move. node: queue link. interval: ticks to the first step.
// add: amount added to the interval after each step. count: number of
// steps. flags: MF_* bits.
struct stepper_move {
    struct move_node node;
    uint32_t interval;
    int16_t add;
    uint16_t count;
    uint8_t flags;
};

// MF_DIR: the direction pin is toggled when this move is loaded.
enum { MF_DIR=1<<0 };

// State of one stepper (config_stepper object). time: step timer.
// interval: current ticks between steps. add: change of the interval per
// step. count: steps (or step edges when double scheduled) left in the
// current move, 0 when idle. next_step_time: clock of the next step.
// step_pulse_ticks: minimum pulse length in ticks. step_pin, dir_pin: output
// pins. position: step position, kept with a bias (see POSITION_BIAS) and
// with the direction folded in. mq: queue of stepper_move entries.
// stop_signal: callback slot registered on a trsync. flags: SF_* bits.
struct stepper {
    struct timer time;
    uint32_t interval;
    int16_t add;
    uint32_t count;
    uint32_t next_step_time, step_pulse_ticks;
    struct gpio_out step_pin, dir_pin;
    uint32_t position;
    struct move_queue_head mq;
    struct trsync_signal stop_signal;
    // gcc (pre v6) does better optimization when uint8_t are bitfields
    uint8_t flags : 8;
};

// Offset applied to the position reported to the host: the value stored at
// configuration is -POSITION_BIAS.
enum { POSITION_BIAS=0x40000000 };

// Flag bits of stepper.flags. SF_LAST_DIR: direction of the last queued
// move. SF_NEXT_DIR: direction requested for the next queued move.
// SF_INVERT_STEP: step pin is active low. SF_NEED_RESET: the stepper was
// stopped and ignores new moves until reset_step_clock. SF_SINGLE_SCHED: one
// event per step edge is used. SF_HAVE_ADD: the current move has a non-zero
// add (used by the AVR variant).
enum {
    SF_LAST_DIR=1<<0, SF_NEXT_DIR=1<<1, SF_INVERT_STEP=1<<2, SF_NEED_RESET=1<<3,
    SF_SINGLE_SCHED=1<<4, SF_HAVE_ADD=1<<5
};

// Loads the next queued move into the stepper, returning SF_DONE (with count
// 0) if the queue is empty, otherwise SF_RESCHEDULE. It sets the interval
// and add, computes the waketime of the first event (with a minimum distance
// from the current time, see the notes in each branch), sets count (doubled
// when step and unstep events are both scheduled), updates position, toggles
// the direction pin when the move carries MF_DIR and frees the move entry.
// Setup a stepper for the next move in its queue
static uint_fast8_t
stepper_load_next(struct stepper *s)
{
    if (move_queue_empty(&s->mq)) {
        // There is no next move - the queue is empty
        s->count = 0;
        return SF_DONE;
    }

    // Load next 'struct stepper_move' into 'struct stepper'
    struct move_node *mn = move_queue_pop(&s->mq);
    struct stepper_move *m = container_of(mn, struct stepper_move, node);
    s->add = m->add;
    s->interval = m->interval + m->add;
    if (HAVE_SINGLE_SCHEDULE && s->flags & SF_SINGLE_SCHED) {
        // QIDI MODIFICATION, recovered from the Box image at 0x0800b424
        // (single scheduling is the branch taken when bit 4 of the flags byte
        // at offset 0x44, SF_SINGLE_SCHED, is set: "lsls r1, r1, #27; bpl"
        // at 0x0800b420).  Upstream:
        //
        //     s->time.waketime += m->interval;
        //
        // The firmware, 0x0800b424..0x0800b43c:
        //
        //   0800b424  ldr  r4, [pc, #108]   ; 0x0800b494 = 0xe0001000 (DWT)
        //   0800b426  ldr  r1, [r4, #4]     ; r1 = DWT->CYCCNT
        //   0800b428  ldr  r4, [r0, #8]     ; r4 = s->time.waketime
        //   0800b42a  adds r1, #175         ; r1 = CYCCNT + 0xaf
        //   0800b42c  add  r3, r4           ; r3 = m->interval + waketime
        //   0800b42e  subs r4, r3, r1
        //   0800b430  bics.w r3, r3, r4, asr #32 ; carry = sign of (r3 - r1)
        //   0800b434  it cs
        //   0800b436  movcs r3, r1          ; if negative, r3 = CYCCNT + 0xaf
        //   0800b43c  str  r3, [r0, #8]     ; s->time.waketime = r3
        //
        // so the new waketime is the later of waketime + m->interval and
        // now + 0xaf (175 ticks, about 2.1 us at 84 MHz), compared as
        // timer_is_before() does.  This is the move-load half of the same
        // clamp that stepper_event_edge() applies for every step inside a
        // move.
        //
        // DEFECT (0x0800b430): the first step of a move that is already
        // late is moved to now + 175 ticks without any report.  The host's
        // step clock and the stepper no longer agree for that move, and
        // nothing tells the host.
        //
        // Both clamps in this function carry compiler.h's branch hint that
        // the clamp is rarely taken.  The image shows it: the DWT address is
        // loaded separately inside each branch (0x0800b424, 0x0800b458) and
        // the flag test is "lsls r1, r1, #27; bpl" (0x0800b420), and the
        // double-scheduling select is "bics.w r4, r3, ip, asr #32; it cs;
        // movcs r4, r1" (0x0800b468..0x0800b46e).  Without the hint in both
        // branches gcc 10.3 hoists the DWT load above the branch (tst.w r1,
        // #16 / beq) and builds that select as "ands.w ...; it cc; movcc".
        uint32_t min_time = timer_read_time() + 0xaf;
        s->time.waketime += m->interval;
#if CONFIG_QIDI_BOX_FIXES
        // J (image 0x0800b424..0x0800b43c): the clamp stays (the late move
        // still runs); fixed: a clamp of more than LATE_TICKS is counted.
        if (unlikely(timer_is_before(s->time.waketime, min_time))) {
            box_fault_late_step(min_time - s->time.waketime);
            s->time.waketime = min_time;
        }
#else
#line 151
        if (unlikely(timer_is_before(s->time.waketime, min_time)))
            s->time.waketime = min_time;
#endif
#line 153
        if (HAVE_AVR_OPTIMIZATION)
            s->flags = m->add ? s->flags|SF_HAVE_ADD : s->flags & ~SF_HAVE_ADD;
        s->count = m->count;
    } else {
        // It is necessary to schedule unstep events and so there are
        // twice as many events.
        //
        // QIDI MODIFICATION, recovered from the Box image at 0x0800b458
        // (double scheduling, the branch taken when SF_SINGLE_SCHED is
        // clear).  Upstream:
        //
        //     s->next_step_time += m->interval;
        //     s->time.waketime = s->next_step_time;
        //
        // The firmware, 0x0800b458..0x0800b476:
        //
        //   0800b458  ldr  r1, [pc, #56]    ; 0x0800b494 = 0xe0001000 (DWT)
        //   0800b45a  ldr  r4, [r0, #28]    ; r4 = s->step_pulse_ticks
        //   0800b45c  ldr  r1, [r1, #4]     ; r1 = DWT->CYCCNT
        //   0800b45e  add  r1, r4           ; r1 = CYCCNT + step_pulse_ticks
        //   0800b460  ldr  r4, [r0, #24]     ; r4 = s->next_step_time
        //   0800b462  add  r3, r4            ; r3 = m->interval + next_step_time
        //   0800b464  sub.w ip, r3, r1
        //   0800b468  bics.w r4, r3, ip, asr #32 ; carry = sign of (r3 - r1)
        //   0800b46c  it cs
        //   0800b46e  movcs r4, r1           ; if negative, r4 = r1
        //   0800b472  str  r3, [r0, #24]     ; s->next_step_time = r3 (unclamped)
        //   0800b476  str  r4, [r0, #8]      ; s->time.waketime = r4
        //
        // so next_step_time keeps the host's schedule and only the timer's
        // waketime is raised to CYCCNT + step_pulse_ticks when it would be
        // earlier.  step_pulse_ticks is read from the stepper (offset 0x1c),
        // not a constant.
        //
        // Effect on the later check: stepper_event_full() (0x0800b49c)
        // still contains upstream's "Stepper too far in past" shutdown.  The
        // clamp above reads CYCCNT after the stepper_event_full() reading
        // that sets min_next_time, so the waketime this function returns
        // can no longer be before min_next_time and that shutdown looks
        // unreachable from this path; that is deduced from the instruction
        // order, not shown by a run.
        //
        // DEFECT (0x0800b468): a late first step of a move is silently
        // delayed to now + step_pulse_ticks; no shutdown, no report.
        // The clamp carries the same branch hint as the one in the
        // single-scheduling branch; see the note there (0x0800b468).
        uint32_t min_time = timer_read_time() + s->step_pulse_ticks;
        s->next_step_time += m->interval;
        s->time.waketime = s->next_step_time;
#if CONFIG_QIDI_BOX_FIXES
        // J (image 0x0800b458..0x0800b476): as above, for double-scheduled
        // steppers; a clamp of more than LATE_TICKS is counted.
        if (unlikely(timer_is_before(s->time.waketime, min_time))) {
            box_fault_late_step(min_time - s->time.waketime);
            s->time.waketime = min_time;
        }
#else
#line 202
        if (unlikely(timer_is_before(s->time.waketime, min_time)))
            s->time.waketime = min_time;
#endif
#line 204
        s->count = (uint32_t)m->count * 2;
    }
    // Add all steps to s->position (stepper_get_position() can calc mid-move)
    if (m->flags & MF_DIR) {
        s->position = -s->position + m->count;
        gpio_out_toggle_noirq(s->dir_pin);
    } else {
        s->position += m->count;
    }

    move_free(m);
    return SF_RESCHEDULE;
}

// Step function for single scheduling: toggles the step pin at each event.
// While steps remain it advances the waketime by the interval (not earlier
// than a minimum time after now) and adds add to the interval; when the move
// is finished it loads the next one. Returns SF_RESCHEDULE or SF_DONE.
// Optimized step function to step on each step pin edge
uint_fast8_t
stepper_event_edge(struct timer *t)
{
    struct stepper *s = container_of(t, struct stepper, time);
    gpio_out_toggle_noirq(s->step_pin);
    uint32_t count = s->count - 1;
    if (likely(count)) {
        // QIDI MODIFICATION, recovered from the Box image at 0x0800db1c.
        // Upstream:
        //
        //     s->count = count;
        //     s->time.waketime += s->interval;
        //     s->interval += s->add;
        //     return SF_RESCHEDULE;
        //
        // This function does not exist out of line in the image: with
        // CONFIG_INLINE_STEPPER_HACK it is inlined into the SysTick handler
        // at 0x0800dad0 (sched_timer_dispatch(), "t->func == NULL" test at
        // 0x0800db06).  The toggle is at 0x0800db0a..0x0800db18 (step pin
        // register and mask at offsets 0x20 / 0x24, ODR at +0x14), the count
        // test at 0x0800db12 / 0x0800db1a (count 0 calls stepper_load_next at
        // 0x0800b400 through 0x0800dbce).  For count != 0:
        //
        //   0800db1c  ldrd r1, r0, [r4, #8]  ; r1 = waketime, r0 = interval
        //   0800db20  ldr.w r2, [r8, #4]     ; r2 = DWT->CYCCNT (r8 = 0xe0001000)
        //   0800db24  str  r3, [r4, #20]     ; s->count = count
        //   0800db26  adds r2, #175          ; r2 = CYCCNT + 0xaf
        //   0800db28  add  r1, r0            ; r1 = waketime + interval
        //   0800db2a  ldrsh.w r3, [r4, #16]  ; r3 = s->add
        //   0800db2e  str  r1, [r4, #8]      ; s->time.waketime = r1
        //   0800db30  sub.w ip, r1, r2
        //   0800db34  cmp.w ip, #0
        //   0800db38  add  r3, r0            ; r3 = interval + add
        //   0800db3a  itt  lt
        //   0800db3c  strlt r2, [r4, #8]     ; waketime = CYCCNT + 0xaf
        //   0800db3e  movlt r1, r2
        //   0800db40  str  r3, [r4, #12]     ; s->interval += s->add
        //
        // so the waketime is the later of (waketime + interval) and
        // (now + 0xaf), where 0xaf = 175 ticks, about 2.1 us at 84 MHz, and
        // the interval update is unchanged.  The clamp is signed, i.e.
        // timer_is_before().  This is the "single scheduling" case:
        // CONFIG_STEPPER_BOTH_EDGE is 1 in the dictionary, so
        // HAVE_EDGE_OPTIMIZATION is true and this edge-toggling function is
        // the one the dispatch inlines; steppers configured with
        // step_pulse_ticks != 0 or invert_step >= 0 get
        // time.func = stepper_event_full instead and do not go through it
        // (they take the t->func call at 0x0800dba2).
        //
        // DEFECT (0x0800db3a): a stepper whose interval is below 175 ticks
        // is limited to one edge per 175 ticks from the current time, and
        // one that has fallen behind is brought forward only that far.  The
        // step count is unchanged but the motion is slower than the host
        // planned, and with "Rescheduled timer in the past" gone (see
        // src/generic/armcm_timer.c, 0x0800dbbc) nothing reports it.
        //
        // Statement order and hint, as the listing above fixes them: the
        // cycle counter is read (0x0800db20) before the count store
        // (0x0800db24); waketime is stored unconditionally (0x0800db2e) and
        // overwritten only by the predicated strlt (0x0800db3c); the
        // interval store comes last (0x0800db40).  The clamp carries the
        // same unlikely() hint as the two in stepper_load_next(): without
        // it gcc 10.3 sinks the waketime store into both arms ("itte ge;
        // strge; movge; strlt") and swaps the registers of waketime and
        // the clamp value.
        uint32_t min_time = timer_read_time() + 0xaf;
        s->count = count;
        s->time.waketime += s->interval;
#if CONFIG_QIDI_BOX_FIXES
        // J (inlined stepper_event_edge, image 0x0800db1c..0x0800db3e): the
        // clamp stays; a clamp of more than LATE_TICKS is counted.
        if (unlikely(timer_is_before(s->time.waketime, min_time))) {
            box_fault_late_step(min_time - s->time.waketime);
            s->time.waketime = min_time;
        }
#else
#line 291
        if (unlikely(timer_is_before(s->time.waketime, min_time)))
            s->time.waketime = min_time;
#endif
#line 293
        s->interval += s->add;
        return SF_RESCHEDULE;
    }
    return stepper_load_next(s);
}

// Minimum instructions between step pulses; step_pulse_ticks up to this value
// selects single scheduling on the AVR variant.
#define AVR_STEP_INSNS 40 // minimum instructions between step gpio pulses

// Step function for the AVR variant: toggles the step pin, then advances the
// waketime and toggles it again within the same event, adds add to the
// interval only when the move has one, and loads the next move when the count
// runs out.
// AVR optimized step function
static uint_fast8_t
stepper_event_avr(struct timer *t)
{
    struct stepper *s = container_of(t, struct stepper, time);
    gpio_out_toggle_noirq(s->step_pin);
    uint16_t *pcount = (void*)&s->count, count = *pcount - 1;
    if (likely(count)) {
        *pcount = count;
        s->time.waketime += s->interval;
        gpio_out_toggle_noirq(s->step_pin);
        if (s->flags & SF_HAVE_ADD)
            s->interval += s->add;
        return SF_RESCHEDULE;
    }
    uint_fast8_t ret = stepper_load_next(s);
    gpio_out_toggle_noirq(s->step_pin);
    return ret;
}

// Step function for double scheduling (a step event, then an unstep event
// step_pulse_ticks later). Toggles the pin; odd counts schedule the unstep
// event at the minimum pulse time, even counts schedule the next step at
// next_step_time (pushed back to the minimum if too close). When a new move
// is loaded too close it is pushed back. Upstream's shutdown("Stepper too far
// in past") follows, but after the QIDI clamp in stepper_load_next (which
// reads the clock after curtime) the loaded waketime is never before
// min_next_time, so that shutdown is unreachable (deduced from the
// instruction order).
// Regular "double scheduled" step function
#line 335
uint_fast8_t
stepper_event_full(struct timer *t)
{
    struct stepper *s = container_of(t, struct stepper, time);
    gpio_out_toggle_noirq(s->step_pin);
    uint32_t curtime = timer_read_time();
    uint32_t min_next_time = curtime + s->step_pulse_ticks;
    s->count--;
    if (likely(s->count & 1))
        // Schedule unstep event
        goto reschedule_min;
    if (likely(s->count)) {
        s->next_step_time += s->interval;
        s->interval += s->add;
        if (unlikely(timer_is_before(s->next_step_time, min_next_time)))
            // The next step event is too close - push it back
            goto reschedule_min;
        s->time.waketime = s->next_step_time;
        return SF_RESCHEDULE;
    }
    uint_fast8_t ret = stepper_load_next(s);
    if (ret == SF_DONE || !timer_is_before(s->time.waketime, min_next_time))
        return ret;
    // Next step event is too close to the last unstep
    int32_t diff = s->time.waketime - min_next_time;
    if (diff < (int32_t)-timer_from_us(1000))
        shutdown("Stepper too far in past");
reschedule_min:
    s->time.waketime = min_next_time;
    return SF_RESCHEDULE;
}

// Entry point used for the step timer events: calls the step function
// selected at build time (edge, AVR or full). With CONFIG_INLINE_STEPPER_HACK
// the scheduler calls it directly for timers that have no function pointer.
// Optimized entry point for step function (may be inlined into sched.c code)
uint_fast8_t
stepper_event(struct timer *t)
{
    if (HAVE_EDGE_OPTIMIZATION)
        return stepper_event_edge(t);
    if (HAVE_AVR_OPTIMIZATION)
        return stepper_event_avr(t);
    return stepper_event_full(t);
}

// Handler for "config_stepper oid=%c step_pin=%c dir_pin=%c invert_step=%c
// step_pulse_ticks=%u". Allocates the stepper, sets up the step pin (idle
// level from invert_step) and dir pin, sets the initial position and
// minimum pulse length and prepares the move queue. Selects single
// scheduling when the build and the arguments allow it (no pulse length and
// invert_step below 0 for the edge variant), otherwise installs
// stepper_event_full as the timer function. No response.
void
command_config_stepper(uint32_t *args)
{
    struct stepper *s = oid_alloc(args[0], command_config_stepper, sizeof(*s));
    int_fast8_t invert_step = args[3];
    s->flags = invert_step > 0 ? SF_INVERT_STEP : 0;
    s->step_pin = gpio_out_setup(args[1], s->flags & SF_INVERT_STEP);
    s->dir_pin = gpio_out_setup(args[2], 0);
    s->position = -POSITION_BIAS;
    s->step_pulse_ticks = args[4];
    move_queue_setup(&s->mq, sizeof(struct stepper_move));
    if (HAVE_EDGE_OPTIMIZATION) {
        if (!s->step_pulse_ticks && invert_step < 0)
            s->flags |= SF_SINGLE_SCHED;
        else
            s->time.func = stepper_event_full;
    } else if (HAVE_AVR_OPTIMIZATION) {
        if (s->step_pulse_ticks <= AVR_STEP_INSNS)
            s->flags |= SF_SINGLE_SCHED;
        else
            s->time.func = stepper_event_full;
    } else if (!CONFIG_INLINE_STEPPER_HACK) {
        s->time.func = stepper_event_full;
    }
}
DECL_COMMAND(command_config_stepper, "config_stepper oid=%c step_pin=%c"
             " dir_pin=%c invert_step=%c step_pulse_ticks=%u");

// Returns the stepper registered under oid.
// Return the 'struct stepper' for a given stepper oid
static struct stepper *
stepper_oid_lookup(uint8_t oid)
{
    return oid_lookup(oid, command_config_stepper);
}

// Handler for "queue_step oid=%c interval=%u count=%hu add=%hi". Queues a
// move of count steps. Shuts down with "Invalid count parameter" if count
// is zero. If the requested direction differs from the last queued one the
// move carries MF_DIR. The move is queued behind the running one, dropped if
// the stepper is waiting for reset_step_clock, or loaded at once with the
// timer started when the stepper is idle. No response.
// Schedule a set of steps with a given timing
void
command_queue_step(uint32_t *args)
{
    struct stepper *s = stepper_oid_lookup(args[0]);
#line 435
    struct stepper_move *m = move_alloc();
    // QIDI MODIFICATION, recovered from the Box image at 0x0800b52a
    // ("cbz r0, 0x800b572", whose target is the function's epilogue).  Same
    // reason as in src/gpiocmds.c: this firmware's move_alloc() can return
    // NULL.
    //
    // DEFECT (0x0800b52a): the whole step block is dropped silently.  The host
    // believes those steps were queued, so the axis position the host tracks
    // and the position the stepper actually reached diverge by args[2] steps,
    // and nothing reports it.  Upstream cannot reach this state at all.
    // Fixed build: move_alloc never returns NULL (basecmd.c, defect A fix);
    // this test is unreachable there.
#line 445
    if (!m)
        return;
    m->interval = args[1];
    m->count = args[2];
    if (!m->count)
        shutdown("Invalid count parameter");
    m->add = args[3];
    m->flags = 0;

#if CONFIG_QIDI_BOX_FIXES
    // A host step command on a stepper an
    // auto-feed drives ends the feed first (queued feed steps dropped,
    // clock and direction given back, MCB_ERROR PREEMPT), so host and feed
    // moves never share the queue and the host's move is timed from the
    // clock the host knows.  The enable output is left as it is, because
    // the host's move needs the driver.  Counted as
    // feed_conflict (conf=) and feed_preempt (pre=).  Task context.
    // FW-1: the ownership test used to run
    // with interrupts on, ahead of move_alloc(), so the feed's timer could
    // take the stepper between the test and the push below.
    // mcb_claim_stepper() returns with interrupts off and no feed owning
    // the stepper, and they stay off until the move is queued.  The feed's
    // moves come from its own pool, so the wait in move_alloc() is not
    // affected by claiming after it.
    if (mcb_claim_stepper(args[0]))
        box_faults.feed_conflict++;
#else
#line 454
    irq_disable();
#endif
#line 455
    uint8_t flags = s->flags;
    if (!!(flags & SF_LAST_DIR) != !!(flags & SF_NEXT_DIR)) {
        flags ^= SF_LAST_DIR;
        m->flags |= MF_DIR;
    }
    if (s->count) {
        s->flags = flags;
        move_queue_push(&m->node, &s->mq);
    } else if (flags & SF_NEED_RESET) {
        move_free(m);
    } else {
        s->flags = flags;
        move_queue_push(&m->node, &s->mq);
        stepper_load_next(s);
        sched_add_timer(&s->time);
    }
    irq_enable();
}
DECL_COMMAND(command_queue_step,
             "queue_step oid=%c interval=%u count=%hu add=%hi");
#if CONFIG_QIDI_BOX_FIXES

/****************************************************************
 * Stepper helpers for the QIDI auto-feed (fixed build)
 ****************************************************************/

// Defect F (DEFECTS.md F: get_last_step_dir 0x08009c20,
// set_last_step_clk 0x0800bb9c, stepper_abort 0x0800bd84, check_queue_empty
// 0x0800bb08) and defect O (box_autofeed.c calls command handlers, which
// send responses, from the SysTick timer).  Fixed: plain C helpers that
// send nothing, keep the clock fields consistent (next_step_time and
// time.waketime together, never under a running stepper) and use
// irq_save()/irq_restore(), so they are safe in timer context (SysTick,
// the auto-feed timer) and in tasks.

// The clock the next queue_step counts from: time.waketime with single
// scheduling, next_step_time with double scheduling (stepper_load_next).
static uint32_t
stepper_last_step_time(struct stepper *s)
{
    if (HAVE_SINGLE_SCHEDULE && s->flags & SF_SINGLE_SCHED)
        return s->time.waketime;
    return s->next_step_time;
}

uint32_t
stepper_get_last_step_time(uint8_t oid)
{
    struct stepper *s = stepper_oid_lookup(oid);
    irqstatus_t flag = irq_save();
    uint32_t t = stepper_last_step_time(s);
    irq_restore(flag);
    return t;
}

// 1 when the stepper has no loaded and no queued move.
int
stepper_is_idle(uint8_t oid)
{
    struct stepper *s = stepper_oid_lookup(oid);
    irqstatus_t flag = irq_save();
    int idle = !s->count && move_queue_empty(&s->mq);
    irq_restore(flag);
    return idle;
}

// Set the clock the next queue_step counts from. Returns -1 and changes
// nothing while the stepper has steps loaded or queued.
int
stepper_set_last_step_time(uint8_t oid, uint32_t clock)
{
    struct stepper *s = stepper_oid_lookup(oid);
    int ret = -1;
    irqstatus_t flag = irq_save();
    if (!s->count && move_queue_empty(&s->mq)) {
        s->next_step_time = s->time.waketime = clock;
        ret = 0;
    }
    irq_restore(flag);
    return ret;
}

// The direction the next queue_step will use (SF_NEXT_DIR).
uint8_t
stepper_get_next_dir(uint8_t oid)
{
    struct stepper *s = stepper_oid_lookup(oid);
    irqstatus_t flag = irq_save();
    uint8_t dir = !!(s->flags & SF_NEXT_DIR);
    irq_restore(flag);
    return dir;
}

void
stepper_set_next_dir(uint8_t oid, uint8_t dir)
{
    struct stepper *s = stepper_oid_lookup(oid);
    irqstatus_t flag = irq_save();
    s->flags = (s->flags & ~SF_NEXT_DIR) | (dir ? SF_NEXT_DIR : 0);
    irq_restore(flag);
}

// Moves waiting in the queue, counted up to limit. The loaded move is not
// counted: stepper_load_next() frees its entry when it loads it.
uint_fast16_t
stepper_queue_depth(uint8_t oid, uint_fast16_t limit)
{
    struct stepper *s = stepper_oid_lookup(oid);
    uint_fast16_t n = 0;
    irqstatus_t flag = irq_save();
    struct move_node *mn = s->mq.first;
    while (mn && n < limit) {
        n++;
        mn = mn->next;
    }
    irq_restore(flag);
    return n;
}

// queue_step for callers inside the firmware. Returns 0 when queued behind a
// running move, 1 when loaded onto an idle stepper, -1 when pool has no
// free entry (nothing changed), -2 when the stepper discards moves until
// reset_step_clock (SF_NEED_RESET), -3 for count 0 (nothing queued;
// a 0 count would run 2^32 edges).  The
// entry comes from the caller's own move pool (move_pool_alloc), never
// from the host pool.  The stepper is looked up before the allocation, so
// a feed entry is only ever used on a configured stepper, whose config
// registered sizeof(struct stepper_move) as an entry size.
int
stepper_queue_step_try(struct move_pool *pool, uint8_t oid, uint32_t interval
                       , uint16_t count, int16_t add)
{
    struct stepper *s = stepper_oid_lookup(oid);
    if (unlikely(!count))
        return -3;
    struct stepper_move *m = move_pool_alloc(pool);
    if (!m)
        return -1;
    m->interval = interval;
    m->count = count;
    m->add = add;
    m->flags = 0;
    int ret = 0;
    irqstatus_t flag = irq_save();
    uint8_t flags = s->flags;
    if (!!(flags & SF_LAST_DIR) != !!(flags & SF_NEXT_DIR)) {
        flags ^= SF_LAST_DIR;
        m->flags |= MF_DIR;
    }
    if (s->count) {
        s->flags = flags;
        move_queue_push(&m->node, &s->mq);
    } else if (flags & SF_NEED_RESET) {
        move_free(m);
        ret = -2;
    } else {
        s->flags = flags;
        move_queue_push(&m->node, &s->mq);
        stepper_load_next(s);
        sched_add_timer(&s->time);
        ret = 1;
    }
    irq_restore(flag);
    return ret;
}

// Defect F, stepper_abort (image 0x0800bd84, the count store at
// 0x0800bdb6): stock zeroes the step count without correcting the position
// and leaves the clock fields stale.  Fixed: the unexecuted steps of the
// loaded move are taken back out of the position (the amount
// stepper_get_position() subtracts mid-move), both clock fields are set to
// now, the step pin returns to its idle level on double-scheduled
// steppers, and every queued move is freed (undoing the SF_LAST_DIR flip
// of each freed MF_DIR move).  SF_NEED_RESET is not set: the
// host never sends stepper_abort, and a set flag would silently discard
// its next queue_step.  Returns the number of steps that
// were dropped (the loaded move's untaken steps, the same amount taken out
// of the position, plus the count of every freed move), so the auto-feed's
// MCB_DONE reports only steps that ran.  Task or timer context.
uint32_t
stepper_abort_queue(uint8_t oid)
{
    struct stepper *s = stepper_oid_lookup(oid);
    irqstatus_t flag = irq_save();
    sched_del_timer(&s->time);
    uint32_t dropped = (s->flags & SF_SINGLE_SCHED) ? s->count : s->count / 2;
    s->position -= dropped;
    s->count = 0;
    s->next_step_time = s->time.waketime = timer_read_time();
    if (!(s->flags & SF_SINGLE_SCHED))
        gpio_out_write(s->step_pin, s->flags & SF_INVERT_STEP);
    while (!move_queue_empty(&s->mq)) {
        struct move_node *mn = move_queue_pop(&s->mq);
        struct stepper_move *m = container_of(mn, struct stepper_move, node);
        // queue_step flips SF_LAST_DIR when it queues an
        // MF_DIR move, but the pin toggles only when the move is loaded.
        // A discarded MF_DIR move never reached the pin, so its flip is
        // undone here; otherwise SF_LAST_DIR is opposite to the pin and
        // the next queued move runs in the wrong direction.
        if (m->flags & MF_DIR)
            s->flags ^= SF_LAST_DIR;
        dropped += m->count;
        move_free(m);
    }
    irq_restore(flag);
    return dropped;
}

// A feed whose stepper ran dry
// would load its next chunk counted from the stale last step time, and
// every overdue step would fire back to back.  When the stepper is idle
// and not waiting for reset_step_clock (SF_NEED_RESET: its moves are
// discarded and the host's reset will set the clock), both clock fields
// are set to now and the distance moved is returned; otherwise nothing
// changes and 0 is returned.  On an idle stepper the last step time is
// never after now, so the unsigned difference is the elapsed time (no
// signed 2^31-tick limit).  Timer or task context.
uint32_t
stepper_retime_idle(uint8_t oid, uint32_t now)
{
    struct stepper *s = stepper_oid_lookup(oid);
    uint32_t moved = 0;
    irqstatus_t flag = irq_save();
    if (!s->count && move_queue_empty(&s->mq) && !(s->flags & SF_NEED_RESET)) {
        moved = now - stepper_last_step_time(s);
        s->next_step_time = s->time.waketime = now;
    }
    irq_restore(flag);
    return moved;
}

// FW-3: 1 when oid names this stepper, so
// the auto-feed can tell which of its objects lost steps to a trsync stop.
// The caller passes the oid of a feed that owns its stepper, which was
// looked up before ownership was taken, so the lookup cannot shut down.
int
stepper_oid_is(uint8_t oid, const void *stepper)
{
    return stepper_oid_lookup(oid) == stepper;
}
#endif
#line 475

// Handler for "set_next_step_dir oid=%c dir=%c". Sets the direction used by
// the next move queued with queue_step. No response.
// Set the direction of the next queued step
void
command_set_next_step_dir(uint32_t *args)
{
    struct stepper *s = stepper_oid_lookup(args[0]);
    uint8_t nextdir = args[1] ? SF_NEXT_DIR : 0;
#if CONFIG_QIDI_BOX_FIXES
    // A host direction change on a stepper an
    // auto-feed drives ends the feed first, as in command_queue_step, so
    // the direction applies to the host's next move and the feed's
    // restore of saved_dir cannot overwrite it later.  Counted once, as
    // feed_preempt.  Task context.
    // FW-1: the test and the write were two
    // separate sections.  mcb_claim_stepper() returns with interrupts off,
    // so no feed can take the stepper before the flag is written.
    mcb_claim_stepper(args[0]);
#else
#line 484
    irq_disable();
#endif
#line 485
    s->flags = (s->flags & ~SF_NEXT_DIR) | nextdir;
    irq_enable();
}
DECL_COMMAND(command_set_next_step_dir, "set_next_step_dir oid=%c dir=%c");

// Handler registered as "get_last_step_dir oid=%c". Returns the next-step
// direction flag as 0 or 1; see the notes below.
// Return the stepper's queued direction flag.
// Image: 0x08009c20, 46 bytes.
//
// Two things about this function are not what its name suggests, and
// both are what the machine code does:
//
//  1. It returns SF_NEXT_DIR, not SF_LAST_DIR.  The image ends with
//     "ldrb r0,[r3,#0x44]; ubfx r0,r0,#1,#1" at 0x08009c40/0x08009c44 -
//     bit 1 of flags, which upstream names SF_NEXT_DIR (the direction a
//     *subsequently* queued move will take).  SF_LAST_DIR is bit 0 and
//     is never read here.
//
//  2. Although it is registered as command 40 ("get_last_step_dir
//     oid=%c", num_args 1, flags 0), it sends no response at all - the
//     function contains no call to the message encoder, and the
//     firmware's message dictionary declares no "last_step_dir"
//     response.  A host that sends this command therefore gets nothing
//     back.  Its real use is as a plain C helper: the MCB helper at
//     0x08009c5c calls it with a synthesised one-word args array to
//     decide whether it must also call command_set_next_step_dir.
//
// It is kept with its recovered signature (a Klipper command taking an
// args array) because that is how both the command table and the
// internal caller invoke it.  QIDI MODIFICATION: it returns int while
// src/qidi/box_autofeed.c declares it uint32_t; that mismatch keeps LTO from
// inlining the call, as the image's "bl" at 0x08009c80 shows
// (box_autofeed.c, at its declarations, gives the evidence).
int
command_get_last_step_dir(uint32_t *args)
{
    struct stepper *s = stepper_oid_lookup(args[0]);
    // No irq_disable here, unlike set_next_step_dir: a single byte load.
    return !!(s->flags & SF_NEXT_DIR);
}
DECL_COMMAND(command_get_last_step_dir, "get_last_step_dir oid=%c");

// Handler for "reset_step_clock oid=%c clock=%u". Sets the time that the
// next step is measured from and clears the need-reset flag. Shuts down with
// "Can't reset time when stepper active" if the stepper has steps pending.
// No response.
// Set an absolute time that the next step will be relative to
void
command_reset_step_clock(uint32_t *args)
{
    struct stepper *s = stepper_oid_lookup(args[0]);
    uint32_t waketime = args[1];
#if CONFIG_QIDI_BOX_FIXES
    // A host reset_step_clock on a stepper an
    // auto-feed drives ended in the "Can't reset time when stepper active"
    // shutdown below, stopping the whole printer.  Two masters on one
    // stepper are unsafe only while both drive it, so the feed is ended
    // first (its queued steps dropped, clock and direction given back,
    // reported as MCB_ERROR PREEMPT) and the host's reset then applies.  A
    // stepper without a feed keeps upstream's shutdown.
    // The enable output is left as it is for the host's moves and the
    // feed object goes back to ARMED (IDLE after an abort).  Task context.
    // FW-1: a feed that took the stepper
    // between an ownership test and the s->count test below would have
    // reached that shutdown.  mcb_claim_stepper() (any oid)
    // returns with interrupts off and no feed owning the stepper.
    mcb_claim_stepper(args[0]);
#else
#line 538
    irq_disable();
#endif
#line 539
    if (s->count)
        shutdown("Can't reset time when stepper active");
    s->next_step_time = s->time.waketime = waketime;
    s->flags &= ~SF_NEED_RESET;
    irq_enable();
}
DECL_COMMAND(command_reset_step_clock, "reset_step_clock oid=%c clock=%u");

// Returns the stepper position in biased form: the stored position minus the
// steps of the current move not yet taken, with the direction flag in the top
// bit folded out. Caller must disable irqs.
// Return the current stepper position.  Caller must disable irqs.
static uint32_t
stepper_get_position(struct stepper *s)
{
    uint32_t position = s->position;
    // If stepper is mid-move, subtract out steps not yet taken
    if (HAVE_SINGLE_SCHEDULE && s->flags & SF_SINGLE_SCHED)
        position -= s->count;
    else
        position -= s->count / 2;
    // The top bit of s->position is an optimized reverse direction flag
    if (position & 0x80000000)
        return -position;
    return position;
}

// Handler for "stepper_get_position oid=%c". Response: "stepper_position"
// with the position minus POSITION_BIAS (signed).
// Report the current position of the stepper
void
command_stepper_get_position(uint32_t *args)
{
    uint8_t oid = args[0];
    struct stepper *s = stepper_oid_lookup(oid);
    irq_disable();
    uint32_t position = stepper_get_position(s);
    irq_enable();
    sendf("stepper_position oid=%c pos=%i", oid, position - POSITION_BIAS);
}
DECL_COMMAND(command_stepper_get_position, "stepper_get_position oid=%c");

// Trsync callback: removes the step timer, takes the position reached, sets
// the count to 0, flags the stepper as needing a reset, sets the dir pin low
// and the step pin to its idle level (except for single scheduling on the
// edge variant), and frees all queued moves. reason is not used.
// Stop all moves for a given stepper (caller must disable IRQs)
static void
stepper_stop(struct trsync_signal *tss, uint8_t reason)
{
    struct stepper *s = container_of(tss, struct stepper, stop_signal);
    sched_del_timer(&s->time);
#if CONFIG_QIDI_BOX_FIXES
    // FW-3: the steps dropped here were
    // still counted by an auto-feed driving this stepper, so MCB_DONE and
    // MCB_QUERY reported steps that never ran.  The loaded move's untaken
    // steps are taken now, before s->count is cleared (the arithmetic of
    // stepper_abort_queue); the queued moves are added as they are freed.
    uint32_t dropped = (HAVE_SINGLE_SCHEDULE && s->flags & SF_SINGLE_SCHED)
                       ? s->count : s->count / 2;
#endif
#line 591
    s->next_step_time = s->time.waketime = 0;
    s->position = -stepper_get_position(s);
    s->count = 0;
    s->flags = (s->flags & (SF_INVERT_STEP|SF_SINGLE_SCHED)) | SF_NEED_RESET;
    gpio_out_write(s->dir_pin, 0);
    if (!(HAVE_EDGE_OPTIMIZATION && s->flags & SF_SINGLE_SCHED))
        gpio_out_write(s->step_pin, s->flags & SF_INVERT_STEP);
    while (!move_queue_empty(&s->mq)) {
        struct move_node *mn = move_queue_pop(&s->mq);
        struct stepper_move *m = container_of(mn, struct stepper_move, node);
#if CONFIG_QIDI_BOX_FIXES
        dropped += m->count;              // FW-3: before the entry is freed
#endif
#line 601
        move_free(m);
    }
#if CONFIG_QIDI_BOX_FIXES
    // FW-3: the feed that owns this stepper, if any, takes the dropped steps
    // out of its count.  Interrupts are off here (see above).
    mcb_steps_dropped(s, dropped);
#endif
#line 603
}

// Handler for "stepper_stop_on_trigger oid=%c trsync_oid=%c". Registers
// the stepper's stop callback on the given trsync. No response.
// Set the stepper to stop on a "trigger event" (used in homing)
void
command_stepper_stop_on_trigger(uint32_t *args)
{
    struct stepper *s = stepper_oid_lookup(args[0]);
    struct trsync *ts = trsync_oid_lookup(args[1]);
    trsync_add_signal(ts, &s->stop_signal, stepper_stop);
}
DECL_COMMAND(command_stepper_stop_on_trigger,
             "stepper_stop_on_trigger oid=%c trsync_oid=%c");

// Shutdown handler. For every stepper it clears the move queue and stops
// the stepper.
void
stepper_shutdown(void)
{
    uint8_t i;
    struct stepper *s;
    foreach_oid(i, s, command_config_stepper) {
        move_queue_clear(&s->mq);
        stepper_stop(&s->stop_signal, 0);
    }
}
DECL_SHUTDOWN(stepper_shutdown);
