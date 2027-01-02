// Commands for controlling GPIO output pins
//
// Copyright (C) 2016-2020  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio_out
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_is_before
#include "command.h" // DECL_COMMAND
#include "sched.h" // sched_add_timer
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // box_faults
#endif
#line 13

// State of one digital output pin (config_digital_out object). timer: event
// timer. on_duration / off_duration: ticks the pin stays on / off while
// software PWM toggling. end_time: clock until which the current state is
// kept (checked when DF_CHECK_END is set). pin: output pin. max_duration:
// longest time, in ticks, the pin may stay away from its default level
// (0 means no limit). cycle_time: software PWM cycle length in ticks.
// mq: queue of pending digital_move entries. flags: DF_* bits.
struct digital_out_s {
    struct timer timer;
    uint32_t on_duration, off_duration, end_time;
    struct gpio_out pin;
    uint32_t max_duration, cycle_time;
    struct move_queue_head mq;
    uint8_t flags;
#if CONFIG_QIDI_BOX_FIXES
    uint8_t oid;            // own oid, for the dout_late report
#endif
#line 28
};

// One queued pin change. node: queue link. waketime: clock at which it is
// applied. on_duration: ticks the pin is on per cycle (0 means off; a value
// of at least cycle_time means always on).
struct digital_move {
    struct move_node node;
    uint32_t waketime, on_duration;
};

// Flag bits of digital_out_s.flags. DF_ON: pin is currently driven high.
// DF_TOGGLING: software PWM is running. DF_CHECK_END: the timer must be
// re-armed at end_time. DF_DEFAULT_ON: the safe (default) level is on.
enum {
    DF_ON=1<<0, DF_TOGGLING=1<<1, DF_CHECK_END=1<<2, DF_DEFAULT_ON=1<<4
};
#if CONFIG_QIDI_BOX_FIXES
// DF_SAFE_END marks an end_time that is the max_duration limit with
// an update queued for a later clock: at end_time the pin goes to its
// default level and the update is loaded at its own clock.
enum { DF_SAFE_END=1<<3 };
#endif
#line 44

static uint_fast8_t digital_load_event(struct timer *timer);

// Timer handler for software PWM. Toggles the pin and flips DF_ON, then sets
// the next wake time to the on or off duration. When DF_CHECK_END is set and
// the next toggle would not be before end_time, it switches the handler to
// digital_load_event and wakes at end_time. Returns SF_RESCHEDULE.
// Software PWM toggle event
static uint_fast8_t
digital_toggle_event(struct timer *timer)
{
    struct digital_out_s *d = container_of(timer, struct digital_out_s, timer);
    gpio_out_toggle_noirq(d->pin);
    d->flags ^= DF_ON;
    uint32_t waketime = d->timer.waketime;
    if (d->flags & DF_ON)
        waketime += d->on_duration;
    else
        waketime += d->off_duration;
    if (d->flags & DF_CHECK_END && !timer_is_before(waketime, d->end_time)) {
        // End of normal pulsing - next event loads new pwm settings
        d->timer.func = digital_load_event;
        waketime = d->end_time;
    }
    d->timer.waketime = waketime;
    return SF_RESCHEDULE;
}

// Timer handler that applies the next queued pin change. Shuts down with
// "Missed scheduling of next digital out event" if the queue is empty. It
// pops one entry, drives the pin on or off according to its on_duration and
// frees the entry. It then decides the new state: constant level (with an
// end time of max_duration if the level differs from the default) or
// software PWM toggling, and checks the next queued entry's clock against
// that end time (shutdown "Scheduled digital out event will exceed
// max_duration" if exceeded). Returns SF_DONE when the pin is not toggling
// and nothing is scheduled, otherwise SF_RESCHEDULE with the next wake time
// and, for PWM, the toggle handler installed.
// Fixed build: no shutdown; at the max_duration end the pin is driven to its
// default level (digital_safe_end) and the event is counted (dout=).
#line 82
// Load next pin output setting
#if CONFIG_QIDI_BOX_FIXES
// Field failure 2026-12-06, box2: "Missed scheduling of next
// digital out event" on the Box heater's software PWM, oid 28, after the
// printer's host sent its refreshes 0.96 s and 0.77 s apart.  A late
// refresh is not unsafe when the pin is driven to its configured default
// level, so the max_duration limit ends in that level instead of a
// shutdown of the whole printer.  The pin is written with its default
// (the heater off), toggling stops, the event is counted (dout=, with the
// oid as doid=), and the next queue_digital_out is accepted as on an idle
// pin: queued at a clock already past, sched_add_timer runs it at once
// (counted as late_timer), so the heater resumes.  An update already
// queued is loaded at its clock, or at once when that clock has passed,
// so its max_duration window counts from when it is really applied.
// Timer context.
static uint_fast8_t
digital_safe_end(struct digital_out_s *d)
{
    uint8_t def = d->flags & DF_DEFAULT_ON;
    gpio_out_write(d->pin, def);
    d->flags = def ? DF_ON | DF_DEFAULT_ON : 0;
    box_faults.dout_late++;
    box_faults.dout_late_oid = d->oid;
    if (move_queue_empty(&d->mq))
        return SF_DONE;
    struct move_node *nn = move_queue_first(&d->mq);
    uint32_t wake = container_of(nn, struct digital_move, node)->waketime;
    uint32_t now = timer_read_time();
    if (timer_is_before(wake, now))
        wake = now;
    d->end_time = d->timer.waketime = wake;
    d->flags |= DF_CHECK_END;
    return SF_RESCHEDULE;
}
#endif
#line 83
static uint_fast8_t
digital_load_event(struct timer *timer)
{
    // Apply next update and remove it from queue
    struct digital_out_s *d = container_of(timer, struct digital_out_s, timer);
#if CONFIG_QIDI_BOX_FIXES
    // An empty queue here means max_duration ran out without a
    // refresh; DF_SAFE_END means the queued update lies beyond it.  Both end
    // in the default level (digital_safe_end) instead of a shutdown.
    if (move_queue_empty(&d->mq) || d->flags & DF_SAFE_END)
        return digital_safe_end(d);
#else
#line 88
    if (move_queue_empty(&d->mq))
        shutdown("Missed scheduling of next digital out event");
#endif
#line 90
    struct move_node *mn = move_queue_pop(&d->mq);
    struct digital_move *m = container_of(mn, struct digital_move, node);
    uint32_t on_duration = m->on_duration;
    uint8_t flags = on_duration ? DF_ON : 0;
    gpio_out_write(d->pin, flags);
    move_free(m);

    // Calculate next end_time and flags
    uint32_t end_time = 0;
    if (!flags || on_duration >= d->cycle_time) {
        // Pin is in an always on or always off state
        if (!flags != !(d->flags & DF_DEFAULT_ON) && d->max_duration) {
            end_time = d->timer.waketime + d->max_duration;
            flags |= DF_CHECK_END;
        }
    } else {
        flags |= DF_TOGGLING;
        if (d->max_duration) {
            end_time = d->timer.waketime + d->max_duration;
            flags |= DF_CHECK_END;
        }
    }
    if (!move_queue_empty(&d->mq)) {
        struct move_node *nn = move_queue_first(&d->mq);
        uint32_t wake = container_of(nn, struct digital_move, node)->waketime;
#if CONFIG_QIDI_BOX_FIXES
        if (flags & DF_CHECK_END && timer_is_before(end_time, wake)) {
            // The next update comes later than max_duration allows:
            // the level just set is held until the max_duration end_time,
            // where digital_safe_end drives the default level and then
            // loads the update at its own clock.
            flags |= DF_SAFE_END;
        } else {
            end_time = wake;
            flags |= DF_CHECK_END;
        }
#else
#line 115
        if (flags & DF_CHECK_END && timer_is_before(end_time, wake))
            shutdown("Scheduled digital out event will exceed max_duration");
        end_time = wake;
        flags |= DF_CHECK_END;
#endif
#line 119
    }
    d->end_time = end_time;
    d->flags = flags | (d->flags & DF_DEFAULT_ON);

    // Schedule next event
    if (!(flags & DF_TOGGLING)) {
        if (!(flags & DF_CHECK_END))
            // Pin not toggling and nothing scheduled
            return SF_DONE;
        d->timer.waketime = end_time;
        return SF_RESCHEDULE;
    }
    uint32_t waketime = d->timer.waketime + on_duration;
    if (flags & DF_CHECK_END && !timer_is_before(waketime, end_time)) {
        d->timer.waketime = end_time;
        return SF_RESCHEDULE;
    }
    d->timer.func = digital_toggle_event;
    d->timer.waketime = waketime;
    d->on_duration = on_duration;
    d->off_duration = d->cycle_time - on_duration;
    return SF_RESCHEDULE;
}

// Handler for "config_digital_out oid=%c pin=%u value=%c default_value=%c
// max_duration=%u". Sets up the pin at the initial value, records whether
// the default level is on and the maximum duration, and prepares the move
// queue. No response.
void
command_config_digital_out(uint32_t *args)
{
    struct gpio_out pin = gpio_out_setup(args[1], !!args[2]);
    struct digital_out_s *d = oid_alloc(args[0], command_config_digital_out
                                        , sizeof(*d));
    d->pin = pin;
    d->flags = (args[2] ? DF_ON : 0) | (args[3] ? DF_DEFAULT_ON : 0);
#if CONFIG_QIDI_BOX_FIXES
    d->oid = args[0];
#endif
#line 155
    d->max_duration = args[4];
#if CONFIG_QIDI_BOX_FIXES
    // Raise the host's dead-man window to the Box's
    // own floor of 10 s.  Written after the stock store, not instead of it,
    // so the #line mapping of the stock build is untouched; the compiler
    // folds the two stores into one.  See BOX_MIN_MAX_DURATION in
    // box_fixes.h for why the window is not what protects the heater and
    // why the floor is 10 s rather than 20 s.
    d->max_duration = box_floor_max_duration(d->max_duration);
#endif
    move_queue_setup(&d->mq, sizeof(struct digital_move));
#if CONFIG_QIDI_BOX_FIXES
    // FW-25: an initial level away from the default is under max_duration
    // too (the host normally refuses such a configuration).  Without this
    // the level stayed with no limit until the first queued update.
    if (!args[2] != !args[3] && d->max_duration) {
        d->end_time = timer_read_time() + d->max_duration;
        d->timer.waketime = d->end_time;
        d->timer.func = digital_load_event;
        d->flags |= DF_CHECK_END;
        sched_add_timer(&d->timer);
    }
#endif
#line 166
}
DECL_COMMAND(command_config_digital_out,
             "config_digital_out oid=%c pin=%u value=%c"
             " default_value=%c max_duration=%u");

// Handler for "set_digital_out_pwm_cycle oid=%c cycle_ticks=%u". Sets the
// software PWM cycle length. Shuts down if queued updates are pending.
void
command_set_digital_out_pwm_cycle(uint32_t *args)
{
    struct digital_out_s *d = oid_lookup(args[0], command_config_digital_out);
    irq_disable();
    if (!move_queue_empty(&d->mq))
        shutdown("Can not set soft pwm cycle ticks while updates pending");
    d->cycle_time = args[1];
    irq_enable();
}
DECL_COMMAND(command_set_digital_out_pwm_cycle,
             "set_digital_out_pwm_cycle oid=%c cycle_ticks=%u");

// Handler for "queue_digital_out oid=%c clock=%u on_ticks=%u". Queues a pin
// change to be applied at the given clock with the given on time. If it is
// the first entry in the queue, the timer is re-armed to load it at that
// clock (unless a running PWM toggle will schedule the load itself). Shuts
// down with "Scheduled digital out event will exceed max_duration" if the
// current end time would be exceeded. No response.
// Fixed build: no shutdown; at the max_duration end the pin is driven to its
// default level (digital_safe_end) and the event is counted (dout=).
#line 183
void
command_queue_digital_out(uint32_t *args)
{
    struct digital_out_s *d = oid_lookup(args[0], command_config_digital_out);
    struct digital_move *m = move_alloc();
    // QIDI MODIFICATION, recovered from the Box image at 0x0800a8f6
    // ("cbz r0, 0x800a912", whose target is the function's "pop" epilogue).
    // Upstream has no such test, because upstream's move_alloc() cannot
    // return - it shuts the MCU down on an empty free list.  This firmware's
    // move_alloc() returns NULL instead (see src/basecmd.c), so QIDI added a
    // test here.
    //
    // DEFECT (0x0800a8f6): the scheduled pin change is dropped silently - no
    // shutdown, no error message, and nothing tells the host that the event it
    // queued will never happen.  In stock, by the time this is reached
    // move_alloc() has already left interrupts masked, so the Box is off the
    // USB bus anyway.  Fixed build: move_alloc never returns NULL (basecmd.c,
    // defect A fix); this test is unreachable there.
#line 199
    if (!m)
        return;
    uint32_t time = m->waketime = args[1];
    m->on_duration = args[2];

    irq_disable();
    int first_on_queue = move_queue_push(&m->node, &d->mq);
    if (!first_on_queue) {
        irq_enable();
        return;
    }
    uint8_t flags = d->flags;
#if CONFIG_QIDI_BOX_FIXES
    if (flags & DF_CHECK_END && timer_is_before(d->end_time, time)) {
        // Later than the max_duration end_time that is pending: that
        // end stays scheduled, and there digital_safe_end drives the
        // default level and loads this update at its own clock.
        d->flags = flags | DF_SAFE_END;
        irq_enable();
        return;
    }
#else
#line 211
    if (flags & DF_CHECK_END && timer_is_before(d->end_time, time))
        shutdown("Scheduled digital out event will exceed max_duration");
#endif
#line 213
    d->end_time = time;
    d->flags = flags | DF_CHECK_END;
    if (flags & DF_TOGGLING && timer_is_before(d->timer.waketime, time)) {
        // digital_toggle_event() will schedule a load event when ready
    } else {
        // Schedule the loading of the parameters at the requested time
        sched_del_timer(&d->timer);
        d->timer.waketime = time;
        d->timer.func = digital_load_event;
        sched_add_timer(&d->timer);
    }
    irq_enable();
}
DECL_COMMAND(command_queue_digital_out,
             "queue_digital_out oid=%c clock=%u on_ticks=%u");

// Handler for "update_digital_out oid=%c value=%c". Immediately sets the
// pin to value and cancels the timer. Shuts down if updates are queued.
// If the new level differs from the default and max_duration is set, a
// timer is started that loads the default after max_duration. No response.
void
command_update_digital_out(uint32_t *args)
{
    struct digital_out_s *d = oid_lookup(args[0], command_config_digital_out);
    sched_del_timer(&d->timer);
    if (!move_queue_empty(&d->mq))
        shutdown("update_digital_out not valid with active queue");
    uint8_t value = args[1], flags = d->flags, on_flag = value ? DF_ON : 0;
    gpio_out_write(d->pin, on_flag);
    if (!on_flag != !(flags & DF_DEFAULT_ON) && d->max_duration) {
        d->timer.waketime = d->end_time = timer_read_time() + d->max_duration;
        d->timer.func = digital_load_event;
        d->flags = (flags & DF_DEFAULT_ON) | on_flag | DF_CHECK_END;
        sched_add_timer(&d->timer);
    } else {
        d->flags = (flags & DF_DEFAULT_ON) | on_flag;
    }
}
DECL_COMMAND(command_update_digital_out, "update_digital_out oid=%c value=%c");

// Shutdown handler. For every digital output the pin is driven to its
// default level, the flags are reset (on only if the default is on) and the
// move queue is cleared.
void
digital_out_shutdown(void)
{
    uint8_t i;
    struct digital_out_s *d;
    foreach_oid(i, d, command_config_digital_out) {
        gpio_out_write(d->pin, d->flags & DF_DEFAULT_ON);
        d->flags = d->flags & DF_DEFAULT_ON ? DF_ON | DF_DEFAULT_ON : 0;
        move_queue_clear(&d->mq);
    }
}
DECL_SHUTDOWN(digital_out_shutdown);

// Handler for "set_digital_out pin=%u value=%c". Sets up the given pin as an
// output at the given value; no object is allocated and there is no response.
void
command_set_digital_out(uint32_t *args)
{
    gpio_out_setup(args[0], args[1]);
}
DECL_COMMAND(command_set_digital_out, "set_digital_out pin=%u value=%c");
