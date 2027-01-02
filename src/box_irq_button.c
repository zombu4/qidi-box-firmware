// QIDI interrupt-driven button input (recovered from firmware)
//
// Recovered from QD_MAX4_BOX_02.03.01.21_20260124.bin, a Klipper
// micro-controller build for stm32f401xc (CLOCK_FREQ 84000000) linked at
// 0x08008000.  The vendored Klipper tree is upstream commit ae227d485cda; the
// image narrows QIDI's base to the 64 upstream commits ae227d48..71433b82,
// which all build the same bytes.
//
// Nothing in this file exists in any upstream Klipper version.  Upstream
// src/buttons.c samples its pins from a periodic timer; this module
// instead wires each pin to an STM32 EXTI line and debounces in a
// one-shot timer that the edge interrupt arms.  The upstream polled
// module is ALSO present in this image (config_buttons at 0x0800d33c,
// buttons_query at 0x0800d59c, buttons_ack at 0x0800d608, buttons_event
// at 0x0800cea8), unchanged apart from the extra buttons_read command, which
// now lives at the end of klipper/src/buttons.c (the id ordering places it
// there) - so the two modules coexist and are independent.
//
// Command ids and parser flags, read out of the command table at
// 0x0801122c (16-byte records {u16 msg_id; u8 num_args; u8 flags;
// u8 num_params; pad; const u8 *param_types; void (*func)(uint32_t*);},
// header at func-12):
//   buttons_read        msg_id 75  num_args 2  flags 0  func 0x0800d679
//                       (declared in klipper/src/buttons.c, not here)
//   irq_button_ack      msg_id 85  num_args 2  flags 0  func 0x0800d0f9
//   irq_button_query    msg_id 86  num_args 1  flags 0  func 0x0800d409
//   config_irq_button   msg_id 87  num_args 5  flags 0  func 0x0800e951
// flags == 0 on all four: none carries HF_IN_SHUTDOWN.
//
// There is no DECL_SHUTDOWN and no DECL_INIT for this module - searching the
// whole decompilation for irq_button_count (0x20000086) finds only
// config_irq_button, irq_button_query, irq_button_ack and the task inlined
// into the main loop.  So in stock the EXTI lines stay unmasked and the
// debounce timers keep running after an MCU shutdown (the fixed build masks
// every configured line in exti_shutdown, box_exti.c), and
// irq_button_count is never cleared except by an MCU reset.  The firmware's
// command table holds exactly 93 commands (msg_id 1..93) and none of them is
// config_reset, so there is no way to re-run config_irq_button from a clean
// slate without resetting the MCU: a host that re-configures nine times hits
// shutdown("Too many irq buttons") on the ninth.

#include "autoconf.h" // CONFIG_CLOCK_FREQ
#include "basecmd.h" // oid_lookup
#include "board/gpio.h" // struct gpio_in
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time, timer_is_before
#include "command.h" // DECL_COMMAND
#include "compiler.h" // container_of
#include "sched.h" // struct timer
#if CONFIG_QIDI_BOX_FIXES
#include <string.h> // memcpy
#include "box_fixes.h" // console_tx_room
#endif
#line 50


/****************************************************************
 * The recovered object
 ****************************************************************/

// One configured interrupt button.  Field offsets come from the
// load/store displacements of the three functions that touch it:
// config_irq_button (0x0800e950, absolute .bss addresses), the EXTI
// callback (0x0800d3cc, displacements from the struct base in r0) and
// the debounce timer event (0x0800d070, displacements from &b->time,
// hence the negative offsets in that function).
//   0x00 oid                 0x2000008c in the first slot
//   0x04 pin.regs            0x20000090
//   0x08 pin.bit             0x20000094
//   0x0c pressed             0x20000098 - last state reported to the host
//   0x0d last_sample         0x20000099 - last level the pin was seen at
//   0x0e report_count        0x2000009a
//   0x0f reports[8]          0x2000009b..0x200000a2
//   0x17 ack_count           0x200000a3
//   0x18 armed               0x200000a4 - debounce timer is scheduled
//   0x1c debounce_ticks      0x200000a8
//   0x20 debounce_end        absolute clock the pin must stay stable to
//   0x24 invert              0x200000b0
//   0x28 time                0x200000b4/b8/bc (next/func/waketime)
// Total 0x34 (52) bytes, which is the stride config_irq_button,
// irq_button_query and irq_button_ack all use (mla r2, #0x34, ...).
struct irq_button {
    uint8_t oid;
    struct gpio_in pin;
    uint8_t pressed, last_sample;
    uint8_t report_count, reports[8];
    uint8_t ack_count;
    uint8_t armed;
    uint32_t debounce_ticks;
    uint32_t debounce_end;
    uint8_t invert;
    struct timer time;
};

// The firmware keeps these in .bss, not in oid_alloc'd memory: the eight
// slots live at 0x2000008c..0x2000022b, the count byte at 0x20000086 and
// the task wake flag at 0x20000088.  config_irq_button does NOT call
// oid_alloc, so an irq button's oid is never entered in the oid table:
// it is not type-checked, it does not stop another config_* command from
// claiming the same oid number, and two irq buttons may carry the same
// oid (only the first would ever be found).
#define MAX_IRQ_BUTTONS 8
static struct irq_button irq_buttons[MAX_IRQ_BUTTONS];
static uint8_t irq_button_count;
// Named irq_button_wake, not irq_buttons_wake: gcc lays .bss out in
// alphabetical order of name within each LTO partition, and the original
// puts this flag at 0x20000088, before the slot array at 0x2000008c - so its
// name sorts after "irq_button_count" and before "irq_buttons".  The name
// irq_buttons_wake sorts after the array and put the flag at 0x20000228.
static struct task_wake irq_button_wake;
#if CONFIG_QIDI_BOX_FIXES
// FW-19: irq_button_query replies held per
// slot until the transmit buffer has room.  Task context only.
static uint8_t irq_query_owed[MAX_IRQ_BUTTONS];
#endif
#line 106


/****************************************************************
 * EXTI plumbing (box_exti.c)
 ****************************************************************/

// Declared here and in box_exti.c; there is no QIDI header in the tree.
// Would belong in a shared header (say box_exti.h): exti_handler_t and the
// exti_setup() prototype.  The two 16-entry tables (exti_handlers at
// 0x200003c0, exti_params at 0x20000400) and the EXTI vectors stay private to
// box_exti.c, and struct irq_button stays private to this file because
// box_exti.c only ever sees the button as the opaque 'arg' pointer.
typedef void (*exti_handler_t)(void *arg);
void exti_setup(struct gpio_in pin, exti_handler_t handler, void *arg);


/****************************************************************
 * Debounce
 ****************************************************************/

// Debounce timer event.  Image: 0x0800d070.
//
// The EXTI callback arms this timer for b->debounce_end; this function
// decides whether the pin has been stable long enough to report.  It
// returns SF_DONE when the pin has settled, so a quiet button costs no
// timer slot at all - which is the whole point of the module.
static uint_fast8_t
irq_button_event(struct timer *t)
{
    struct irq_button *b = container_of(t, struct irq_button, time);
    uint32_t curtime = timer_read_time();
    // The EXTI callback may have pushed debounce_end further out while
    // this timer was already on the list; re-arm for the new deadline.
    if (timer_is_before(curtime, b->debounce_end)) {
        b->time.waketime = b->debounce_end;
        return SF_RESCHEDULE;
    }
    uint8_t val = gpio_in_read(b->pin);
    if (val != b->last_sample) {
        // The pin moved again since it was last sampled: restart the
        // whole debounce window from now.  This is the only place that
        // handles a pin which bounced back to the reported level, since
        // the EXTI callback deliberately ignores that case.
        b->last_sample = val;
        b->debounce_end = curtime + b->debounce_ticks;
        b->time.waketime = b->debounce_end;
        return SF_RESCHEDULE;
    }
    // Stable for a full debounce window.  Report only a real change.
    if (b->pressed != val) {
        b->pressed = val;
#if CONFIG_QIDI_BOX_FIXES
        // FW-12: with the queue full the new
        // level was lost and the host could stay at the opposite one.  Queued
        // levels alternate, so the newest one is the opposite of val:
        // dropping it leaves the queue ending at val, still alternating, at
        // the cost of one press/release pair.  The note on the dropped report
        // below describes the stock build.
        if (b->report_count < sizeof(b->reports))
            b->reports[b->report_count++] = val;
        else
            b->report_count--;
#else
#line 157
        if (b->report_count < sizeof(b->reports))
            b->reports[b->report_count++] = val;
#endif
#line 159
        // Note the placement: in the image the wake is issued at
        // 0x0800d0d2, which is the branch target of the "buffer full"
        // test at 0x0800d0c2, so the task is woken even when the report
        // was dropped.  And b->pressed was already updated above, so a
        // report dropped here is lost for good, not merely delayed -
        // the host never learns of this transition.
        sched_wake_task(&irq_button_wake);
    }
    // Disarm.  Returning SF_DONE takes the timer off the scheduler list,
    // and clearing 'armed' lets the next edge re-arm it.  Both happen in
    // timer-interrupt context, which cannot be preempted by an EXTI
    // interrupt because the EXTI lines are given NVIC priority 6 while
    // Klipper's stm32 timer runs at priority 2.
    b->armed = 0;
    return SF_DONE;
}

// EXTI callback for one button.  Image: 0x0800d3cc.
//
// Runs in EXTI interrupt context with the pending bit already cleared.
static void
irq_button_isr(void *arg)
{
    struct irq_button *b = arg;
#if CONFIG_QIDI_BOX_FIXES
    // FW-10: irq_button_event (SysTick,
    // priority 2) preempts this handler (priority 6).  Between the stores of
    // last_sample and debounce_end it saw the new level with the old
    // deadline and reported it without debounce.  The sample and the state
    // update now run with interrupts off.  irq_save/irq_restore, because
    // command_config_irq_button calls this with interrupts already off.
    // 'armed' is set before the timer is listed, so nothing clears it before
    // sched_add_timer, which masks for itself.  A pin back at the reported
    // level changes nothing, as in stock.
    irqstatus_t flag = irq_save();
    uint32_t curtime = timer_read_time();
    uint8_t val = gpio_in_read(b->pin);
    if (val == b->pressed) {
        irq_restore(flag);
        return;
    }
    b->last_sample = val;
    b->debounce_end = curtime + b->debounce_ticks;
    uint8_t armed = b->armed;
    b->armed = 1;
    irq_restore(flag);
    if (armed)
        return;
#else
#line 183
    uint32_t curtime = timer_read_time();
    uint8_t val = gpio_in_read(b->pin);
    // If the pin is back at the reported level there is nothing to
    // debounce, so debounce_end is not extended and last_sample is left at
    // the glitch level.  An armed timer then fires at its deadline, sees the
    // pin differ from last_sample, restarts one full window, and only the
    // second firing finds it stable, reports nothing and disarms.
    //
#line 190
    if (val == b->pressed)
        return;
    b->last_sample = val;
    b->debounce_end = curtime + b->debounce_ticks;
    if (b->armed)
        // Timer already on the scheduler list; it will pick up the new
        // deadline itself.  Re-adding it here would corrupt the list.
        return;
    b->armed = 1;
#endif
#line 199
    b->time.waketime = b->debounce_end;
    // sched_add_timer brackets its work with irq_save/irq_restore, so it
    // is safe from interrupt context even against the higher-priority
    // timer interrupt.
    sched_add_timer(&b->time);
}


/****************************************************************
 * Commands
 ****************************************************************/

// Configure one interrupt-driven button.  Image: 0x0800e950, 458 bytes.
//
// Unlike upstream config_buttons this takes a single pin, not a count,
// so one object is one button; and it does the whole EXTI/SYSCFG/NVIC
// setup in the same function (in the image it is inline; here the second
// half is exti_setup() in box_exti.c, the id ordering of the static strings
// placing it in a separate file).
void
command_config_irq_button(uint32_t *args)
{
    if (irq_button_count >= MAX_IRQ_BUTTONS)
        // static_string_id 35
        shutdown("Too many irq buttons");
#if CONFIG_QIDI_BOX_FIXES
    // A second button configured with an oid that
    // already has a slot is accepted as stock does (a refusal would break
    // a host config), but reported once: irq_button_query and
    // irq_button_ack find only the first slot of an oid, so the second pin
    // is never queried.  QIDI's config has one pin, so this never fires on
    // this printer.  Configuration time, task context.
    {
        uint_fast8_t j;
        for (j = 0; j < irq_button_count; j++)
            if (irq_buttons[j].oid == (uint8_t)args[0]) {
                output("!!warnning:irq_button oid %u configured twice"
                       , args[0]);
                break;
            }
    }
#endif
#line 224
    struct irq_button *b = &irq_buttons[irq_button_count++];
    b->oid = args[0];
    // All four remaining arguments are read before anything else is
    // stored: the image loads args[3]/args[4] (ldrd r5, r3, [ip, #12] at
    // 0x0800e980) and args[1]/args[2] (ldrd r1, r2, [ip, #4] at 0x0800e984)
    // before the byte store of 'invert' at 0x0800e990, and keeps
    // debounce_us in r5 across the gpio_in_setup call.  pin and pull_up are
    // bytes: the image narrows both (uxtb r1, r1 / uxtb r2, r2 at
    // 0x0800e98c) before the call at 0x0800e994.  Of the read orders
    // tried, only pin, pull_up, debounce_us, invert gives gcc 10.3 the two
    // ldrd pairs and the "mov ip, r0" at 0x0800e95e that the image has.
#if CONFIG_QIDI_BOX_FIXES
    // pull_up is passed on signed, as upstream's
    // buttons and gpio_in_setup take it, so a host -1 (pull-down) is not
    // narrowed to 255.
    uint8_t pin = args[1];
    int32_t pull_up = args[2];
#else
#line 235
    uint8_t pin = args[1], pull_up = args[2];
#endif
#line 236
    uint32_t debounce_us = args[3];
    uint8_t invert = args[4];
    // args[4] is stored and then never read by anything.  Searching the
    // whole decompilation for offset 0x24 of this struct (0x200000b0 in
    // the first slot) finds only this store; neither the EXTI callback
    // nor the debounce event nor irq_button_query nor the task applies
    // it.  So 'invert' is accepted and has no effect: every state this
    // module reports is the raw pin level.
    b->invert = invert;
    b->pin = gpio_in_setup(pin, pull_up);

    // Debounce window, clamped to 50 ms.  The image compares against
    // 50000 and substitutes 50000 from 50000 up (cmp r5, r3 / movcs r5, r3
    // at 0x0800e9aa), then multiplies by 84, which is
    // CONFIG_CLOCK_FREQ/1000000 for this 84 MHz build - i.e.
    // timer_from_us().  The clamp is silent: a host asking for 1 s of
    // debounce silently gets 50 ms.  50000*84 = 4200000 ticks, so the
    // multiply cannot overflow, and the clamp is what guarantees that.
#if CONFIG_QIDI_BOX_FIXES
    if (debounce_us > 49999) {
        // The 50 ms clamp is kept (it is what QIDI
        // tested, and it keeps debounce_us * 84 in range) and reported once
        // per config_irq_button.  The host asks for 200000 us.
        output("!!warnning:irq_button debounce %u us clamped to 50000"
               , debounce_us);
        debounce_us = 50000;
    }
#else
#line 254
    if (debounce_us > 49999)
        debounce_us = 50000;
#endif
#line 256
    b->debounce_ticks = debounce_us * (CONFIG_CLOCK_FREQ / 1000000);
    // A debounce_us of 0 is accepted and gives debounce_ticks == 0, so
    // the timer fires on the first pass through the scheduler and the
    // pin is accepted as "stable" immediately.

    // Seed the state machine with the current level so that configuring
    // a button does not immediately report it.
    // pressed is stored before last_sample (strb r3, [r6, #12] at
    // 0x0800e9c4, then strb r3, [r6, #13] at 0x0800e9c6).
    uint8_t val = gpio_in_read(b->pin);
    b->pressed = val;
    b->last_sample = val;
    b->report_count = 0;
    b->ack_count = 0;
    b->armed = 0;
    b->time.func = irq_button_event;

    // The EXTI half of the setup - line from the pin's bit mask, port
    // select, EXTICR, edge masks, handler tables and NVIC enable - is in
    // box_exti.c; see exti_setup there for the ordering and DEFECT notes.
    exti_setup(b->pin, irq_button_isr, b);
#if CONFIG_QIDI_BOX_FIXES
    // An edge between the seed sample above and
    // the PR clear in exti_setup was discarded; run the EXTI callback once
    // with interrupts off, which arms the debounce timer if the level
    // already differs (it returns at once when the level equals pressed).
    irq_disable();
    irq_button_isr(b);
    irq_enable();
#endif
#line 277
}
DECL_COMMAND(command_config_irq_button, "config_irq_button oid=%c pin=%u"
             " pull_up=%u debounce_us=%u invert=%u");

// Finding a configured interrupt button by oid is written out inside
// irq_button_query (0x0800d408) and irq_button_ack (0x0800d0f8): a linear
// scan over the first irq_button_count slots, comparing the oid byte at
// stride 0x34.  The index is a full-width int: the image compares it
// with the count directly (cmp r2, r4 at 0x0800d428 and 0x0800d10e) with
// no uxtb, and after the match it goes straight to the slot (mla at
// 0x0800d11e and in query after the beq at 0x0800d424) with no NULL test,
// so there is no separate lookup function returning a pointer.  In query
// the slot is used inside the loop (the found path leaves the loop by the
// beq at 0x0800d424); in ack the loop only searches (rotated, entered by the
// b.n at 0x0800d10a, left on a match by falling through the bne at
// 0x0800d11a) and the update follows it.
//
// Note what happens on a miss: both commands return quietly.  Every
// other command in this firmware routes an unknown oid through
// shutdown("Invalid oid type"); these two do not.  For irq_button_query
// that means no response of any kind is sent, so a host waiting for
// irq_button_state waits forever.

// Report a button's current level immediately.  Image: 0x0800d408.
//
// This bypasses the debounce machinery entirely: it reads the pin and
// sends that one byte, with count=1.  It does not consult b->pressed, it
// does not touch report_count or ack_count, and it does not apply
// b->invert.  So the state it reports can disagree with the last
// irq_button_state the host received, and it is not debounced.
void
command_irq_button_query(uint32_t *args)
{
    uint8_t oid = args[0];
    int i;
    for (i = 0; i < irq_button_count; i++) {
        struct irq_button *b = &irq_buttons[i];
        if (b->oid != oid)
            continue;
#if CONFIG_QIDI_BOX_FIXES
        // Defect G4 (DEFECTS.md G; irq_button_query, image
        // 0x0800d408): stock reads the raw pin.  Fixed: the debounced level
        // b->pressed, the same raw-polarity value the event reports carry.
        uint8_t state = b->pressed;
        // FW-19: console_sendf drops a
        // message that does not fit, and the host waits for this reply.
        // Without room (same rule as FW-11), or with an earlier reply still
        // held, the reply is counted and irq_buttons_task sends it.
        if (irq_query_owed[i] || console_tx_room() < 2 * MESSAGE_MAX) {
            if (irq_query_owed[i] < 0xff)
                irq_query_owed[i]++;
            sched_wake_task(&irq_button_wake);
            return;
        }
#else
#line 316
        uint8_t state = gpio_in_read(b->pin);
#endif
#line 317
        sendf("irq_button_state oid=%c count=%c state=%*s", oid, 1, 1, &state);
        return;
    }
#if CONFIG_QIDI_BOX_FIXES
    // G4: an unknown oid is reported instead of ignored.
    output("!!warnning:irq_button unknown oid=%c", oid);
#endif
#line 320
}
DECL_COMMAND(command_irq_button_query, "irq_button_query oid=%c");

// Acknowledge reports.  Image: 0x0800d0f8.
//
// This is the whole function: one subtraction.  It does not clear or
// shift b->reports and it does not touch b->report_count - the task
// below has already cleared report_count when it sent the message, so by
// the time an ack arrives there is nothing left to retire.  b->ack_count
// is therefore a pure bookkeeping byte: the task adds the number of
// states it sent, this command subtracts the number the host confirms,
// and NO code anywhere reads the result - it is not in the
// irq_button_state message (which carries the report count, not
// ack_count) and it is not tested anywhere.  Being a uint8_t it wraps
// silently in either direction: it underflows the moment a host acks a
// state it was sent before the last MCU reset, and it wraps after 256
// unacknowledged states.  Nothing observes either.
void
command_irq_button_ack(uint32_t *args)
{
    uint8_t oid = args[0];
    int i;
    for (i = 0; i < irq_button_count; i++)
        if (irq_buttons[i].oid == oid)
            break;
#if CONFIG_QIDI_BOX_FIXES
    // G4: an unknown oid is reported instead of ignored.
    if (i >= irq_button_count) {
        output("!!warnning:irq_button unknown oid=%c", oid);
        return;
    }
#else
#line 345
    if (i >= irq_button_count)
        return;
#endif
#line 347
    struct irq_button *b = &irq_buttons[i];
    uint8_t count = args[1];
    // No irq_disable, and none needed: nothing in interrupt context
    // touches ack_count.
    b->ack_count -= count;
}
DECL_COMMAND(command_irq_button_ack, "irq_button_ack oid=%c count=%c");

// Send out buffered state changes.  Image: inlined by LTO into the main
// loop at 0x0800871e..0x08008768.
void
irq_buttons_task(void)
{
    if (!sched_check_wake(&irq_button_wake))
        return;
    // The index is a full-width int: the loop compares it with the count
    // directly ("adds r7, #1; cmp r7, r9" at 0x08008760) with no uxtb.
#if CONFIG_QIDI_BOX_FIXES
    // FW-11: set when a message is held back
    // for lack of transmit room.
    uint8_t again = 0;
#endif
#line 364
    int i;
    for (i = 0; i < irq_button_count; i++) {
        struct irq_button *b = &irq_buttons[i];
#if CONFIG_QIDI_BOX_FIXES
        // Defect G2 (DEFECTS.md G; button task inlined at image
        // 0x08008738..0x08008768): stock latches the count, sends, then
        // clears report_count with interrupts enabled, losing a press the
        // debounce timer adds meanwhile.  Fixed: the reports are copied and
        // report_count cleared with interrupts off, then the copy is sent.
        // Task context.
        //
        // FW-11: report_count was cleared
        // before sendf, and console_sendf drops a message that does not
        // fit, so the reports were lost.  They now stay queued until there
        // is room for this message (encoder maximum MESSAGE_MAX) plus one
        // reply; the task wakes itself until then.
        if (b->report_count) {
            if (console_tx_room() < 2 * MESSAGE_MAX) {
                again = 1;
                break;
            }
            irq_disable();
            uint8_t count = b->report_count, reports[sizeof(b->reports)];
            memcpy(reports, b->reports, count);
            b->report_count = 0;
            b->ack_count += count;
            irq_enable();
            sendf("irq_button_state oid=%c count=%c state=%*s"
                  , b->oid, count, count, reports);
        }
        // FW-19: irq_button_query replies
        // that found no room are sent here, under the same room rule, so a
        // host waiting for one still gets it.
        while (irq_query_owed[i]) {
            if (console_tx_room() < 2 * MESSAGE_MAX) {
                again = 1;
                break;
            }
            irq_query_owed[i]--;
            uint8_t state = b->pressed;
            sendf("irq_button_state oid=%c count=%c state=%*s"
                  , b->oid, 1, 1, &state);
        }
        if (again)
            break;
#else
#line 367
        uint8_t count = b->report_count;
        if (!count)
            continue;
        sendf("irq_button_state oid=%c count=%c state=%*s"
              , b->oid, count, count, b->reports);
        // DEFECT: this read-modify-write of report_count and ack_count
        // runs with interrupts enabled.  There is no cpsid/cpsie
        // anywhere in the loop at 0x08008738..0x08008768, unlike the
        // upstream buttons task in the same function, which does mask.
        // 'count' was latched before sendf; if irq_button_event appends
        // a report while sendf is copying the message out, the store
        // below zeroes report_count and that state is thrown away
        // without ever being sent.  Upstream avoids this by never
        // clearing report_count in the task - the host retires entries
        // with buttons_ack, which shifts the array with interrupts
        // disabled.
        b->report_count = 0;
        b->ack_count += count;
#endif
#line 385
    }
#if CONFIG_QIDI_BOX_FIXES
    // FW-11 and FW-19: something
    // is still held for lack of transmit room; run again.
    if (again)
        sched_wake_task(&irq_button_wake);
#endif
#line 386
}
DECL_TASK(irq_buttons_task);

