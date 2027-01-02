// Commands for controlling hardware based pulse-width-modulator pins
//
// Copyright (C) 2016  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio_pwm
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_is_before
#include "command.h" // DECL_COMMAND
#include "sched.h" // sched_add_timer
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // box_faults
#endif
#line 13

// State of one hardware PWM output (config_pwm_out object). timer: timer
// that applies queued values. pin: PWM pin. max_duration: longest time, in
// ticks, a non-default value may be held (0 means no limit).
// default_value: safe value used at shutdown. mq: queue of pwm_move entries.
struct pwm_out_s {
    struct timer timer;
    struct gpio_pwm pin;
    uint32_t max_duration;
    uint16_t default_value;
#if CONFIG_QIDI_BOX_FIXES
    uint8_t oid;            // own oid, for the pwm_late report
#endif
#line 23
    struct move_queue_head mq;
};

// One queued PWM update: node is the queue link, waketime the clock at which
// it is applied and value the PWM value to write.
struct pwm_move {
    struct move_node node;
    uint32_t waketime;
    uint16_t value;
};

// Stock only; pwm_end_event is not compiled in the fixed build. Timer
// handler that shuts down with "Missed scheduling of next hard pwm event". No
// code installs it; the only other use is the test in command_queue_pwm_out.
#if CONFIG_QIDI_BOX_FIXES
// pwm_safe_event takes pwm_end_event's place.  It runs at the end of
// a max_duration window without a refresh, or at the end of the window when
// the next update lies beyond it: it writes the default value instead of
// shutting the printer down, counts the event (pwm=, with the oid as
// poid=), and loads a queued update at its own clock (at once when that
// clock has passed).  pwm_event is the timer function again afterwards, so
// the next queue_pwm_out is accepted normally.  Timer context.
static uint_fast8_t pwm_event(struct timer *timer);

static uint_fast8_t
pwm_safe_event(struct timer *timer)
{
    struct pwm_out_s *p = container_of(timer, struct pwm_out_s, timer);
    gpio_pwm_write(p->pin, p->default_value);
    box_faults.pwm_late++;
    box_faults.pwm_late_oid = p->oid;
    p->timer.func = pwm_event;
    if (move_queue_empty(&p->mq))
        return SF_DONE;
    struct move_node *nn = move_queue_first(&p->mq);
    uint32_t wake = container_of(nn, struct pwm_move, node)->waketime;
    uint32_t now = timer_read_time();
    if (timer_is_before(wake, now))
        wake = now;
    p->timer.waketime = wake;
    return SF_RESCHEDULE;
}
#else
#line 37
static uint_fast8_t
pwm_end_event(struct timer *timer)
{
    shutdown("Missed scheduling of next hard pwm event");
}
#endif
#line 42

// Timer handler that applies the next queued PWM value: it pops one entry,
// writes its value to the pin and frees it. It returns SF_DONE when the
// queue is then empty, otherwise sets the waketime to the next entry and
// returns SF_RESCHEDULE. Shuts down with "Scheduled pwm event will exceed
// max_duration" if the next entry is further away than max_duration while
// the value just written is not the default.
// Fixed build: no shutdown; at the max_duration end the pin is driven to its
// default level (pwm_safe_event) and the event is counted (pwm=).
#line 49
static uint_fast8_t
pwm_event(struct timer *timer)
{
    // Apply next update and remove it from queue
    struct pwm_out_s *p = container_of(timer, struct pwm_out_s, timer);
    struct move_node *mn = move_queue_pop(&p->mq);
    struct pwm_move *m = container_of(mn, struct pwm_move, node);
    uint16_t value = m->value;
    gpio_pwm_write(p->pin, value);
    move_free(m);

    // Check if more updates queued
    //
    // QIDI MODIFICATION, recovered from the Box image at 0x0800d2f8
    // (pwm_event; it is reached only through the timer list, never by name).
    // Upstream has:
    //
    //     if (move_queue_empty(&p->mq)) {
    //         if (value == p->default_value || !p->max_duration)
    //             return SF_DONE;
    //         // Start the safety timeout
    //         p->timer.waketime += p->max_duration;
    //         p->timer.func = pwm_end_event;
    //         return SF_RESCHEDULE;
    //     }
    //
    // The image keeps none of that.  After move_free() it reloads p->mq.first
    // and branches on it alone:
    //
    //   0800d30c  ldr   r2, [r0, #24]    ; reload p->mq.first
    //   0800d30e  str   r3, [r1, #0]     ; move_free_list = mn
    //   0800d310  cbnz  r2, 0x800d316    ; queue not empty -> schedule next
    //   0800d312  mov   r0, r2           ; r0 = 0
    //   0800d314  pop   {r4, pc}         ; return SF_DONE
    //
    // r2 is zero on that path, so the return value is SF_DONE unconditionally.
    // There is no test of default_value or max_duration, no store to
    // timer.func, and the function's literal pool holds no pointer to
    // pwm_end_event.  The rest of pwm_event is unchanged: the non-empty path
    // at 0x0800d316-0x0800d334 still carries the max_duration check and the
    // shutdown (id 27, "Scheduled pwm event will exceed max_duration").
    //
    // DEFECT (0x0800d310): max_duration does nothing on a hard PWM output once
    // the host stops queueing updates.  The safety timeout is what makes
    // max_duration a safety feature - upstream arms pwm_end_event so that a
    // host which stops talking causes shutdown("Missed scheduling of next hard
    // pwm event") and the pin goes to its shutdown state.  Here the last value
    // written simply stays applied for as long as the Box has power.  The
    // shutdown string is still in the firmware's dictionary, and pwm_end_event
    // is still in the image (0x0800becc), but nothing can ever arm it: its
    // address appears only in the comparison in command_queue_pwm_out below.
    // Note that upstream's soft-PWM path in src/gpiocmds.c still has its
    // equivalent check - the dictionary carries both "Missed scheduling of
    // next digital out event" and "Scheduled digital out event will exceed
    // max_duration" - so this hole is specific to outputs on a hardware timer
    // channel.
#if CONFIG_QIDI_BOX_FIXES
    // The max_duration timeout the image dropped (DEFECT 0x0800d310
    // above) is restored, ending in the default value (pwm_safe_event)
    // instead of upstream's shutdown: a non-default value with a
    // max_duration and no refresh queued is held for max_duration only.
    if (move_queue_empty(&p->mq)) {
        if (value == p->default_value || !p->max_duration)
            return SF_DONE;
        p->timer.waketime += p->max_duration;
        p->timer.func = pwm_safe_event;
        return SF_RESCHEDULE;
    }
#else
#line 106
    if (move_queue_empty(&p->mq))
        return SF_DONE;
#endif
#line 108

    // Schedule next update
    struct move_node *nn = move_queue_first(&p->mq);
    uint32_t wake = container_of(nn, struct pwm_move, node)->waketime;
#if CONFIG_QIDI_BOX_FIXES
    if (value != p->default_value && p->max_duration
        && timer_is_before(p->timer.waketime + p->max_duration, wake)) {
        // The next update comes later than max_duration allows: the
        // value is held for max_duration, then pwm_safe_event writes the
        // default and loads the update at its own clock.
        p->timer.waketime += p->max_duration;
        p->timer.func = pwm_safe_event;
        return SF_RESCHEDULE;
    }
#else
#line 112
    if (value != p->default_value && p->max_duration
        && timer_is_before(p->timer.waketime + p->max_duration, wake))
        shutdown("Scheduled pwm event will exceed max_duration");
#endif
#line 115
    p->timer.waketime = wake;
    return SF_RESCHEDULE;
}

// Handler for "config_pwm_out oid=%c pin=%u cycle_ticks=%u value=%hu
// default_value=%hu max_duration=%u". Sets up the PWM pin with its cycle
// length and initial value, and stores the default value and maximum
// duration. No response.
void
command_config_pwm_out(uint32_t *args)
{
    struct gpio_pwm pin = gpio_pwm_setup(args[1], args[2], args[3]);
    struct pwm_out_s *p = oid_alloc(args[0], command_config_pwm_out
                                    , sizeof(*p));
    p->pin = pin;
    p->default_value = args[4];
#if CONFIG_QIDI_BOX_FIXES
    p->oid = args[0];
#endif
#line 131
    p->max_duration = args[5];
#if CONFIG_QIDI_BOX_FIXES
    // The hardware-PWM half of the same floor.  See
    // BOX_MIN_MAX_DURATION in box_fixes.h and the note in
    // command_config_digital_out.
    p->max_duration = box_floor_max_duration(p->max_duration);
#endif
    p->timer.func = pwm_event;
    move_queue_setup(&p->mq, sizeof(struct pwm_move));
#if CONFIG_QIDI_BOX_FIXES
    // FW-25: as for digital outputs, an initial value away from the default
    // is under max_duration too; without this it had no limit until the
    // first queued update.
    if ((uint16_t)args[3] != p->default_value && p->max_duration) {
        p->timer.func = pwm_safe_event;
        p->timer.waketime = timer_read_time() + p->max_duration;
        sched_add_timer(&p->timer);
    }
#endif
#line 140
}
DECL_COMMAND(command_config_pwm_out,
             "config_pwm_out oid=%c pin=%u cycle_ticks=%u value=%hu"
             " default_value=%hu max_duration=%u");

// Handler for "queue_pwm_out oid=%c clock=%u value=%hu". Queues a PWM value
// to be applied at the given clock. If the queue was empty, the timer is
// restarted to apply it at that clock. Shuts down with "Scheduled pwm event
// will exceed max_duration" if the timer function is pwm_end_event and the
// new clock is later than the timer's waketime. No response.
// Fixed build: no shutdown; at the max_duration end the pin is driven to its
// default level (pwm_safe_event) and the event is counted (pwm=).
#line 144
void
command_queue_pwm_out(uint32_t *args)
{
    struct pwm_out_s *p = oid_lookup(args[0], command_config_pwm_out);
    struct pwm_move *m = move_alloc();
    // QIDI MODIFICATION, recovered from the Box image at 0x0800d518.
    // Upstream dereferences the result of move_alloc() unchecked, because
    // upstream's move_alloc() never returns NULL (it calls
    // shutdown("Move queue overflow")).  In this firmware move_alloc() is
    // inlined into this handler (src/basecmd.c describes the out-of-line copy
    // at 0x080095e4) and its empty-free-list case is not a shutdown:
    //
    //   0800d50e  mrs  r1, PRIMASK       ; irq_save
    //   0800d512  cpsid i
    //   0800d516  ldr  r4, [r2, #0]      ; m = move_free_list
    //   0800d518  cbz  r4, 0x800d572     ; if (!m) goto overflow
    //   0800d51e  msr  PRIMASK, r1       ; irq_restore - the only restore
    //   0800d572  ldmia.w sp!, {r3, r4, r5, lr}   ; pop the frame
    //   0800d576  ldr  r0, [pc, #32]     ; the "Move queue overflow" output
    //                                    ;   encoder struct, 0x080102b0
    //   0800d578  b.w  0x80083a4         ; tail call command_sendf
    //
    // So the handler emits the output() message and returns without touching
    // m (no NULL dereference: the branch skips every use of it); the stores to
    // m->waketime / m->value, the queue push and the timer setup are all
    // skipped.
    //
    // DEFECT (0x0800d518, 0x0800d572): the branch lands past the
    // "msr PRIMASK, r1" at 0x0800d51e, so the handler returns with interrupts
    // still masked for good.  The USB interrupt is never serviced again, and
    // the message that was just queued is never transmitted, because
    // command_sendf only fills the transmit buffer.  The host sees the Box go
    // silent with no reason reported.  The PWM value the host asked for is
    // also dropped.  Same defect as move_alloc() in src/basecmd.c.  Fixed
    // build: move_alloc never returns NULL (basecmd.c, defect A fix); this
    // test is unreachable there.
#line 178
    if (!m)
        return;
    m->waketime = args[1];
    m->value = args[2];

#if CONFIG_QIDI_BOX_FIXES
    // The push, the test of the pending timer and the re-arm run
    // as one interrupt-free section. With interrupts open between them,
    // pwm_safe_event could fire, load this entry and arm pwm_event; the code
    // below would then re-arm pwm_event on an empty queue.
    irqstatus_t flag = irq_save();
    if (!move_queue_push(&m->node, &p->mq)) {
        irq_restore(flag);
        return;
    }
    sched_del_timer(&p->timer);
    if (p->timer.func == pwm_safe_event
        && timer_is_before(p->timer.waketime, m->waketime)) {
        // Later than the pending max_duration end: that end stays
        // scheduled (put back unchanged), and pwm_safe_event writes the
        // default there and loads this update at its own clock.
        sched_add_timer(&p->timer);
        irq_restore(flag);
        return;
    }
    p->timer.func = pwm_event;
    p->timer.waketime = m->waketime;
    sched_add_timer(&p->timer);
    irq_restore(flag);
#else
    // The stock lines are the #else branch, as
    // in gpiocmds.c, instead of unreachable code after a return.
#line 183
    irq_disable();
    int need_add_timer = move_queue_push(&m->node, &p->mq);
    irq_enable();
    if (!need_add_timer)
        return;

    // queue was empty and a timer needs to be added
    sched_del_timer(&p->timer);
    if (p->timer.func == pwm_end_event
        && timer_is_before(p->timer.waketime, m->waketime))
        shutdown("Scheduled pwm event will exceed max_duration");
    p->timer.func = pwm_event;
    p->timer.waketime = m->waketime;
    sched_add_timer(&p->timer);
#endif
#line 197
}
DECL_COMMAND(command_queue_pwm_out, "queue_pwm_out oid=%c clock=%u value=%hu");

// Shutdown handler. For every PWM output it writes the default value, sets
// the timer function back to pwm_event and clears the move queue.
void
pwm_shutdown(void)
{
    uint8_t i;
    struct pwm_out_s *p;
    foreach_oid(i, p, command_config_pwm_out) {
        gpio_pwm_write(p->pin, p->default_value);
        p->timer.func = pwm_event;
        move_queue_clear(&p->mq);
    }
}
DECL_SHUTDOWN(pwm_shutdown);

// Handler for "set_pwm_out pin=%u cycle_ticks=%u value=%hu". Sets up the
// given PWM pin with that cycle and value; no object is allocated and there
// is no response.
void
command_set_pwm_out(uint32_t *args)
{
    gpio_pwm_setup(args[0], args[1], args[2]);
}
DECL_COMMAND(command_set_pwm_out,
             "set_pwm_out pin=%u cycle_ticks=%u value=%hu");
