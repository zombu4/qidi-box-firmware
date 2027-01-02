// Report on user interface buttons
//
// Copyright (C) 2018  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio_in
#include "board/irq.h" // irq_disable
#include "command.h" // DECL_COMMAND
#include "sched.h" // struct timer
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#if CONFIG_QIDI_BOX_FIXES
#include "board/misc.h" // timer_read_time, timer_from_us
#endif
#line 12

// State of a group of polled buttons (config_buttons object). time: polling
// timer. rest_ticks: ticks between polls. pressed: debounced state bitmask
// (one bit per button). last_pressed: raw state of the previous poll.
// report_count / reports: queued state changes not yet acknowledged (up to
// 8). ack_count: running count of acknowledged reports, sent with each
// report. retransmit_state: BF_* marker or countdown until a retransmit.
// retransmit_count: countdown start value for retransmits. button_count:
// number of pins. pins: the input pins (stored after the structure).
struct buttons {
    struct timer time;
    uint32_t rest_ticks;
    uint8_t pressed, last_pressed;
    uint8_t report_count, reports[8];
    uint8_t ack_count, retransmit_state, retransmit_count;
    uint8_t button_count;
    struct gpio_in pins[0];
};

// Values of retransmit_state. BF_NO_RETRANSMIT: bit set when no countdown is
// running. BF_PENDING: a report must be sent now. BF_ACKED: everything sent
// was acknowledged.
enum { BF_NO_RETRANSMIT = 0x80, BF_PENDING = 0xff, BF_ACKED = 0xfe };

// Task wake flag, raised when a report or a retransmit is due.
static struct task_wake buttons_wake;

// Timer handler run every rest_ticks. Reads all pins into a bitmask and
// compares it with the debounced state; a change that is the same in two
// consecutive polls updates the state and queues a report (and wakes
// buttons_task). It also counts down the retransmit timer and wakes the task
// when it expires. Returns SF_RESCHEDULE.
static uint_fast8_t
buttons_event(struct timer *t)
{
    struct buttons *b = container_of(t, struct buttons, time);

    // Read pins
    uint8_t i, bit, status = 0;
    for (i = 0, bit = 1; i < b->button_count; i++, bit <<= 1) {
        uint8_t val = gpio_in_read(b->pins[i]);
        if (val)
            status |= bit;
    }

    // Check if any pins have changed since last time
    uint8_t diff = status ^ b->pressed;
    if (diff) {
        // At least one pin has changed - do button debouncing
        uint8_t debounced = ~(status ^ b->last_pressed);
        if (diff & debounced) {
            // Pin has been consistently different - report it
            b->pressed = (b->pressed & ~debounced) | (status & debounced);
            if (b->report_count < sizeof(b->reports)) {
                b->reports[b->report_count++] = b->pressed;
                sched_wake_task(&buttons_wake);
                b->retransmit_state = BF_PENDING;
            }
        }
    }
    b->last_pressed = status;

    // Check if a retransmit is needed
    uint8_t retransmit_state = b->retransmit_state;
    if (!(retransmit_state & BF_NO_RETRANSMIT)) {
        retransmit_state--;
        if (retransmit_state & BF_NO_RETRANSMIT)
            // timeout - do retransmit
            sched_wake_task(&buttons_wake);
        b->retransmit_state = retransmit_state;
    }

    // Reschedule timer
    b->time.waketime += b->rest_ticks;
    return SF_RESCHEDULE;
}

// Handler for "config_buttons oid=%c button_count=%c". Allocates the object
// with room for button_count pins. Shuts down with "Max of 8 buttons" if more
// than 8 are requested. No response.
void
command_config_buttons(uint32_t *args)
{
#if CONFIG_QIDI_BOX_FIXES
    // FW-18: button_count was narrowed to a
    // byte before the limit check, so 256 made an object with no pins.  The
    // check below sees the full value.
    uint32_t button_count = args[1];
#else
#line 95
    uint8_t button_count = args[1];
#endif
#line 96
    if (button_count > 8)
        shutdown("Max of 8 buttons");
    struct buttons *b = oid_alloc(
        args[0], command_config_buttons
        , sizeof(*b) + sizeof(b->pins[0]) * button_count);
    b->button_count = button_count;
    b->time.func = buttons_event;
}
DECL_COMMAND(command_config_buttons, "config_buttons oid=%c button_count=%c");

// Handler for "buttons_add oid=%c pos=%c pin=%u pull_up=%c". Sets up input
// pin number pos (shut down with "Set button past maximum button count" if
// out of range). Response: "buttons_read_state" with the oid and the level
// read from the pin just configured.
void
command_buttons_add(uint32_t *args)
{
    // QIDI MODIFICATION: the oid is read into a byte once and that byte is
    // used both for the lookup and for the report below - the image loads it
    // with "ldrb r5, [r0, #0]" at 0x0800e85a and hands the same r5 to sendf
    // ("mov r1, r5" at 0x0800e8aa).  Upstream passes args[0] to oid_lookup.
    uint8_t oid = args[0];
    struct buttons *b = oid_lookup(oid, command_config_buttons);
#if CONFIG_QIDI_BOX_FIXES
    // FW-18: pos was narrowed to a byte
    // before the range check, so pos=256 set up pin 0.  The check below sees
    // the full value.
    uint32_t pos = args[1];
#else
#line 119
    uint8_t pos = args[1];
#endif
#line 120
    if (pos >= b->button_count)
        shutdown("Set button past maximum button count");
    b->pins[pos] = gpio_in_setup(args[2], args[3]);
    // QIDI MODIFICATION, recovered from the Box image at 0x0800e8a0 (function
    // 0x0800e854, 114 bytes).  Upstream ends with the store above.  The image
    // then samples the pin it has just configured and reports the level to the
    // host:
    //
    //   0800e89c  add.w r4, r4, r7, lsl #3     ; &b->pins[pos] - 0x20
    //   0800e8a0  ldrd  r2, r3, [r4, #32]      ; pins[pos].regs, pins[pos].bit
    //   0800e8a4  ldr   r2, [r2, #16]          ; GPIOx_IDR
    //   0800e8a6  ldr   r0, [pc, #44]          ; 0x08010390, encoder, msg id 129
    //   0800e8a8  tst   r2, r3                 ; IDR & bit
    //   0800e8aa  mov   r1, r5                 ; oid
    //   0800e8ac  ite   ne
    //   0800e8ae  movne r2, #1                 ; state = 1 if the pin is high
    //   0800e8b0  moveq r2, #0                 ;         0 if it is low
    //   0800e8b8  b.w   0x80083a4              ; tail call command_sendf
    //
    // The encoder 0x08010390 is message id 129 with two parameters, the
    // response "buttons_read_state oid=%c state=%u" of the firmware's own
    // dictionary (upstream has no such message).  The state field is the raw
    // pin level, 0 or 1, as it reads right after gpio_in_setup() has applied
    // pull_up: it is not inverted for a pull-up button, and it is a single
    // sample taken when the command arrives, not the debounced value that
    // buttons_event() later keeps in b->pressed.  One message is sent for
    // every buttons_add command; nothing in this function waits for or
    // depends on a host reply.
#if CONFIG_QIDI_BOX_FIXES
    // The sample is taken 50 us after
    // gpio_in_setup, not within nanoseconds of enabling the pull-up, so the
    // line has settled (the internal pull-up of about 40 kOhm with up to
    // about 200 pF settles within that; an estimate, not a measurement).
    // Configuration context.
    uint32_t settle = timer_read_time() + timer_from_us(50);
    while (timer_is_before(timer_read_time(), settle))
        ;
#endif
#line 148
    sendf("buttons_read_state oid=%c state=%u", oid,
          gpio_in_read(b->pins[pos]));
}
DECL_COMMAND(command_buttons_add,
             "buttons_add oid=%c pos=%c pin=%u pull_up=%c");

// Handler for "buttons_query oid=%c clock=%u rest_ticks=%u
// retransmit_count=%c invert=%c". Stops polling, sets the first poll clock and
// interval, stores the retransmit count and the initial state (from the
// invert argument), clears the report queue and, if rest_ticks is non-zero,
// starts the timer. Shuts down with "Invalid buttons retransmit count" if
// retransmit_count has bit 7 set. No response.
void
command_buttons_query(uint32_t *args)
{
    struct buttons *b = oid_lookup(args[0], command_config_buttons);
    sched_del_timer(&b->time);
    b->time.waketime = args[1];
    b->rest_ticks = args[2];
    b->pressed = b->last_pressed = args[4];
    b->ack_count = b->report_count = 0;
    b->retransmit_state = BF_ACKED;
    b->retransmit_count = args[3];
    if (b->retransmit_count >= BF_NO_RETRANSMIT)
        shutdown("Invalid buttons retransmit count");
    if (! b->rest_ticks)
        return;
    sched_add_timer(&b->time);
}
DECL_COMMAND(command_buttons_query,
             "buttons_query oid=%c clock=%u rest_ticks=%u retransmit_count=%c"
             " invert=%c");

// Handler for "buttons_ack oid=%c count=%c". Adds count to the acknowledged
// total and drops that many reports from the front of the queue. When all
// queued reports are acknowledged the retransmit state becomes BF_ACKED. No
// response.
void
command_buttons_ack(uint32_t *args)
{
    struct buttons *b = oid_lookup(args[0], command_config_buttons);
    uint8_t count = args[1];
    b->ack_count += count;
    irq_disable();
    if (count >= b->report_count) {
        b->report_count = 0;
        b->retransmit_state = BF_ACKED;
    } else {
        uint8_t pending = b->report_count - count, i;
        for (i=0; i<pending; i++)
            b->reports[i] = b->reports[i+count];
        b->report_count = pending;
    }
    irq_enable();
}
DECL_COMMAND(command_buttons_ack, "buttons_ack oid=%c count=%c");

// Notes on the object layout of the image follow.
// Upstream src/buttons.c's object, as this image allocates it.
// command_config_buttons (0x0800d33c) calls
// oid_alloc(args[0], command_config_buttons, (button_count + 4) * 8) and
// stores button_count at offset 0x1e and the event function at 0x04, so
// the fixed part is 4*8 = 0x20 bytes followed by the pins array - which
// is upstream's field list exactly:
//   0x00 time, 0x0c rest_ticks, 0x10 pressed, 0x11 last_pressed,
//   0x12 report_count, 0x13 reports[8], 0x1b ack_count,
//   0x1c retransmit_state, 0x1d retransmit_count, 0x1e button_count,
//   0x20 pins[]

// Handler for "buttons_read oid=%c pos=%u". Response: "buttons_read_state"
// with the oid and the current level of pin number pos. See the notes below.
// Read one pin of an upstream polled buttons object right now.
// Image: 0x0800d678, 66 bytes.
//
// A QIDI addition to the otherwise unmodified upstream module: it gives
// the host an immediate, un-debounced level for a single pin, without
// waiting for the buttons_state stream.  The pin is read as
// (regs->IDR & bit) != 0 and sent as %u, so the response is always 0
// or 1; the object's 'invert' handling in buttons_query is not applied.
//
// DEFECT: pos is not range-checked.  Upstream command_buttons_add
// refuses pos >= b->button_count with shutdown("Set button past maximum
// button count"); this command has no such test - the image computes
// the pin address as base + pos*8 + 0x20 and dereferences it
// unconditionally.  A pos beyond button_count reads 8 bytes of whatever
// follows the object in the dynamic allocation area and uses the first
// word as a GPIO register pointer, so the load at offset 0x10 from it
// can fault or read an arbitrary peripheral register.  pos is declared
// %u, so a host can pass any 32-bit value, of which the low byte is
// used (the image loads args[1] as a byte).
void
command_buttons_read(uint32_t *args)
{
    uint8_t oid = args[0];
    struct buttons *b = oid_lookup(oid, command_config_buttons);
#if CONFIG_QIDI_BOX_FIXES
    // FW-16: pos was narrowed to a byte
    // before the range check, so pos=256 read pin 0.  The check below sees
    // the full value.
    uint32_t pos = args[1];
#else
#line 243
    uint8_t pos = args[1];
#endif
#line 244
#if CONFIG_QIDI_BOX_FIXES
    // Defect G5 (DEFECTS.md G; buttons_read, image 0x0800d678):
    // stock reads pins[pos] for any pos.  Fixed: a pos past button_count is
    // reported and answered, because the host waits for the
    // buttons_read_state reply.  Task context.
    // The answer is state 1, the reading
    // the host takes as "absent" (feed_slot.py:386-389), and a pos whose
    // pin buttons_add never set (pins[pos].regs NULL, which reads as a
    // constant 0, "present") is answered the same way: an unknown pin is
    // reported as absent, so no feeder acts on a slot it cannot read.
    if (pos >= b->button_count) {
        output("!!warnning:buttons_read pos=%u past count=%u"
               , pos, b->button_count);
        sendf("buttons_read_state oid=%c state=%u", oid, 1);
        return;
    }
    if (!b->pins[pos].regs) {
        output("!!warnning:buttons_read pos=%u pin not set", pos);
        sendf("buttons_read_state oid=%c state=%u", oid, 1);
        return;
    }
#endif
#line 244
    sendf("buttons_read_state oid=%c state=%u", oid, gpio_in_read(b->pins[pos]));
}
DECL_COMMAND(command_buttons_read, "buttons_read oid=%c pos=%u");

// Background task. For each buttons object with a report pending, it reads
// the report count with interrupts disabled, sets the retransmit countdown
// and sends "buttons_state" with the oid, the acknowledged count and the
// queued report bytes (state=%*s). Nothing is sent if the queue is empty.
void
buttons_task(void)
{
    if (!sched_check_wake(&buttons_wake))
        return;
    uint8_t oid;
    struct buttons *b;
    foreach_oid(oid, b, command_config_buttons) {
        // See if need to transmit buttons_state
        if (b->retransmit_state != BF_PENDING)
            continue;
        // Generate message
        irq_disable();
        uint8_t report_count = b->report_count;
        if (!report_count) {
            irq_enable();
            continue;
        }
        b->retransmit_state = b->retransmit_count;
        irq_enable();
        sendf("buttons_state oid=%c ack_count=%c state=%*s"
              , oid, b->ack_count, report_count, b->reports);
    }
}
DECL_TASK(buttons_task);
