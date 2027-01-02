// QIDI "static out" GPIO commands (recovered from firmware)
//
// Recovered from QD_MAX4_BOX_02.03.01.21_20260124.bin, a Klipper
// micro-controller build for stm32f401xc (CLOCK_FREQ 84000000) linked at
// 0x08008000.  The vendored Klipper tree is upstream commit ae227d485cda; the
// image narrows QIDI's base to the 64 upstream commits ae227d48..71433b82,
// which all build the same bytes.
//
// Neither command exists in any upstream Klipper version.  They are a
// stripped-down parallel to upstream src/gpiocmds.c's digital_out object:
// an output pin that is written the instant the command arrives, with no
// timer, no move queue, no soft PWM and no max_duration safety.
//
// Command ids and parser flags, read out of the command table at
// 0x0801122c (16-byte records {u16 msg_id; u8 num_args; u8 flags;
// u8 num_params; pad; const u8 *param_types; void (*func)(uint32_t*);},
// header at func-12):
//   queue_static_out    msg_id 13  num_args 3  flags 0  func 0x08009711
//   config_static_out   msg_id 14  num_args 5  flags 0  func 0x08009655
// flags == 0 on both: neither carries HF_IN_SHUTDOWN, so neither can be
// used to put a pin in a safe state once the MCU has shut down.  Nor is
// there a DECL_SHUTDOWN for this object type - searching the whole
// decompilation for the type key 0x08009655 finds exactly two users, the
// two commands below - so a static_out pin keeps whatever level it last
// had across an MCU shutdown.

// Defect H (DEFECTS.md) is the three omissions points 2 and 3
// below describe: default_value and max_duration are dropped, clock is
// ignored, and there is no shutdown handler.  The fixed build fixes
// all three.  Everything below #if CONFIG_QIDI_BOX_FIXES
// is the fix; the #else arm is the recovered stock code, unchanged, so the
// stock variant stays the reference image it is meant to be.
//
// Nothing on this printer configures a static output today: static_out
// appears nowhere in klippy.log, and the only host module that names it,
// heater_air_core.so, is not loaded and is in no config file.  The fix
// therefore removes a latent hazard rather than changing observed
// behaviour, and it is written to follow the conventions of the object it
// parallels (upstream digital_out) exactly rather than invent its own.

#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // gpio_out_setup
#include "command.h" // DECL_COMMAND
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#if CONFIG_QIDI_BOX_FIXES
#include "board/misc.h" // timer_read_time
#include "compiler.h" // container_of
#include "sched.h" // sched_add_timer
#include "box_fixes.h" // box_faults, box_floor_max_duration
#endif


/****************************************************************
 * How this differs from upstream digital_out, and why it exists
 ****************************************************************/

// Upstream src/gpiocmds.c is present in this image unchanged
// (config_digital_out at 0x0800a85c allocates 0x34 bytes and writes pin
// at 0x18, max_duration at 0x20, mq at 0x28/0x2c, flags at 0x30, which
// is upstream struct digital_out_s field for field).  Upstream gives an
// output pin:
//   - a struct timer and a digital_load_event/digital_toggle_event pair,
//   - a move queue, so "queue_digital_out oid clock on_ticks" schedules
//     the change for an absolute MCU clock,
//   - a cycle_time, so on_ticks < cycle_time becomes software PWM,
//   - max_duration plus DF_CHECK_END, so a pin left away from its
//     default_value for too long triggers
//     shutdown("Scheduled digital out event will exceed max_duration"),
//   - DF_DEFAULT_ON and a DECL_SHUTDOWN that drives the pin back to its
//     default_value when the MCU shuts down.
//
// QIDI's static_out keeps only the pin.  What changed, each point read
// off the machine code:
//
//  1. The object is 12 bytes, not 52: config_static_out calls
//     oid_alloc(args[0], command_config_static_out, 0xc) at 0x08009672.
//     Only the 8-byte struct gpio_out is ever stored into it
//     (the ldm/stm pair of two words at 0x08009678/0x0800967c); the
//     remaining 4 bytes are never touched and stay zero from oid_alloc's
//     memset.
//     So the original struct has at least one more member after the
//     pin (a single uint8_t already makes sizeof 12 with alignment
//     padding).  Nothing reads or writes it, so the image does not show
//     its type or name; it is spelled below as an unused byte so that
//     sizeof matches the allocation.
//
//  2. config_static_out ignores default_value (args[3]) and
//     max_duration (args[4]) completely.  The handler loads only args[1]
//     and args[2] ("ldrd r1, r2, [r0, #4]" at 0x08009656) and never
//     touches args[3] or args[4].  The two parameters are parsed and
//     discarded; there is nothing in the object for them to go into.
//
//  3. queue_static_out ignores clock (args[1]) completely and writes the
//     pin immediately.  The handler loads only args[2] ("ldr r2, [r0, #8]"
//     at 0x08009730) and never reads args[1].  There is no move_alloc,
//     no move_queue_push and no sched_add_timer anywhere in its 54 bytes.
//
//  4. on_ticks is used only for its truth value: non-zero drives the pin
//     high, zero drives it low.  The handler writes the pin's bit mask
//     to the port's BSRR (offset 0x18) for high and bit<<16 for low
//     (0x08009738 / 0x0800973c..0x0800973e), which is exactly what
//     gpio_out_write() compiles to.  There is no cycle_time, so no PWM.
//
// Why a separate command exists, read off those four points: this pin is
// written straight from the command handler, so it needs no move slot
// (it can never provoke "Move queue overflow"), it works before
// finalize_config has sized the move queue, it can never provoke
// "Missed scheduling of next digital out event" or the max_duration
// shutdown, and it costs 12 bytes of dynamic memory instead of 52.  The
// price is that the host cannot time the change: the pin flips whenever
// the command is parsed, with no relation to the clock it passes.

#if CONFIG_QIDI_BOX_FIXES

/****************************************************************
 * Defect H
 ****************************************************************/

// The object of the fixed build.  It is a fixed-build-only type, so its
// size is free; the 12-byte stock layout is reproduced in the #else arm.
// It is upstream digital_out_s minus the move queue and the soft-PWM
// cycle, which static_out does not have and which this change does not
// add: the point of the command is that it never needs a move slot.
struct static_out_s {
    struct timer time;
    struct gpio_out pin;
    uint32_t max_duration;      // 0 means "no limit"; floored (box_fixes.h)
    uint32_t end_time;          // when the max_duration window runs out
    uint32_t next_clock;        // clock of the one queued change
    uint8_t oid;                // for the sout= / soid= report
    uint8_t flags;
    uint8_t pending_on;         // level the queued change will write
};

enum {
    SOF_ON = 1,                 // the pin is driven high right now
    SOF_DEFAULT_ON = 2,         // default_value is high
    SOF_PENDING = 4,            // next_clock / pending_on hold a change
    SOF_CHECK_END = 8,          // end_time holds an armed window
};

// Set time.waketime to whichever of the queued change and the window end
// comes first, and say whether the timer has to stay in the list at all.
static uint_fast8_t
static_out_arm(struct static_out_s *so)
{
    uint8_t flags = so->flags;
    if (flags & SOF_PENDING) {
        so->time.waketime = (flags & SOF_CHECK_END)
                            && timer_is_before(so->end_time, so->next_clock)
                            ? so->end_time : so->next_clock;
        return SF_RESCHEDULE;
    }
    if (flags & SOF_CHECK_END) {
        so->time.waketime = so->end_time;
        return SF_RESCHEDULE;
    }
    return SF_DONE;
}

// Drive the pin to 'on', recompute the flags, and arm the max_duration
// window when that leaves the pin away from its default.  SOF_PENDING is
// carried through untouched, so a change still queued behind this one is
// not lost.  This is the body of upstream command_update_digital_out,
// which is the behaviour a static output should have had.
static uint_fast8_t
static_out_apply(struct static_out_s *so, uint8_t on)
{
    uint8_t keep = so->flags & (SOF_DEFAULT_ON | SOF_PENDING);
    gpio_out_write(so->pin, on);
    so->flags = keep | (on ? SOF_ON : 0);
    if (!on != !(keep & SOF_DEFAULT_ON) && so->max_duration) {
        so->flags |= SOF_CHECK_END;
        so->end_time = timer_read_time() + so->max_duration;
    }
    return static_out_arm(so);
}

// The object's own timer.  It serves two events, and when both are due the
// window wins: a pin held away from its default past its window must go to
// the default even if the host has a later change queued for it.
//
// The window running out is NOT a shutdown.  That is the rule the whole
// fixed build follows for a late or missing host command (defect A and the
// soft/hard PWM safe ends in gpiocmds.c and pwmcmds.c): drive the pin to
// its safe level, count the event, and carry on, because a shutdown here
// would stop a print over a filament box.
static uint_fast8_t
static_out_event(struct timer *t)
{
    struct static_out_s *so = container_of(t, struct static_out_s, time);
    uint8_t flags = so->flags;
    if ((flags & SOF_CHECK_END)
        && (!(flags & SOF_PENDING)
            || !timer_is_before(so->next_clock, so->end_time))) {
        uint8_t default_on = flags & SOF_DEFAULT_ON;
        gpio_out_write(so->pin, default_on);
        so->flags = (flags & SOF_PENDING) | default_on
                    | (default_on ? SOF_ON : 0);
        box_faults.sout_late++;
        box_faults.sout_late_oid = so->oid;
        return static_out_arm(so);
    }
    so->flags = flags & ~SOF_PENDING;
    return static_out_apply(so, so->pending_on);
}

// Configure a static output pin.
//
// Argument order as in the stock handler and in upstream
// config_digital_out: gpio_out_setup before oid_alloc, so the pin is
// driven to 'value' even if oid_alloc then shuts down.
//
// Fixes the first half of defect H: default_value (args[3]) and
// max_duration (args[4]) are stored instead of dropped.
// FW-20: an initial level away from the default arms the window here, from
// the MCU clock at configuration.  Without it a level set by
// config_static_out stayed on with no limit when the host sent no update.
void
command_config_static_out(uint32_t *args)
{
    struct gpio_out pin = gpio_out_setup(args[1], !!args[2]);
    struct static_out_s *so = oid_alloc(args[0], command_config_static_out
                                        , sizeof(*so));
    so->pin = pin;
    so->oid = args[0];
    so->time.func = static_out_event;
    so->max_duration = box_floor_max_duration(args[4]);
    so->flags = args[3] ? SOF_DEFAULT_ON : 0;
    // FW-20: static_out_apply sets SOF_ON and arms the window when the
    // initial level is away from the default.
    if (static_out_apply(so, !!args[2]) == SF_RESCHEDULE)
        sched_add_timer(&so->time);
}
DECL_COMMAND(command_config_static_out, "config_static_out oid=%c pin=%u"
             " value=%c default_value=%c max_duration=%u");

// Set a static output pin at a given clock.
//
// Fixes the second half of defect H: clock (args[1]) is honoured.  A clock
// still ahead schedules the change on the object's own timer; a clock that
// has already passed is applied at once, which is the treatment every
// other late command gets in the fixed build.
//
// One pending change per object, and a newer one replaces it.  The object
// has no move queue to hold a second entry, and queue_static_out has no
// reply, so the host cannot be told that a change was superseded; dropping
// the newer value would leave the pin at the older one, which is worse.
//
// sched_del_timer runs before any waketime write, so a timer already in
// the scheduler's list is never re-linked while it is queued - the rule
// gpiocmds.c and box_autofeed.c already follow.
void
command_queue_static_out(uint32_t *args)
{
    struct static_out_s *so = oid_lookup(args[0], command_config_static_out);
    uint32_t clock = args[1];
    uint8_t on = !!args[2];
    uint_fast8_t res;

    sched_del_timer(&so->time);
    if (timer_is_before(timer_read_time(), clock)) {
        so->next_clock = clock;
        so->pending_on = on;
        so->flags |= SOF_PENDING;
        res = static_out_arm(so);
    } else {
        so->flags &= ~SOF_PENDING;
        res = static_out_apply(so, on);
    }
    if (res == SF_RESCHEDULE)
        sched_add_timer(&so->time);
}
DECL_COMMAND(command_queue_static_out,
             "queue_static_out oid=%c clock=%u on_ticks=%u");

// Shutdown handler, the third half of defect H: every static output goes to
// its default_value, as upstream digital_out_shutdown does.  The objects
// are walked with foreach_oid and never with oid_lookup: oid_lookup calls
// shutdown() when the type does not match, and a shutdown handler that can
// itself shut down is a fault loop.
void
static_out_shutdown(void)
{
    uint8_t i;
    struct static_out_s *so;
    foreach_oid(i, so, command_config_static_out) {
        uint8_t default_on = so->flags & SOF_DEFAULT_ON;
        gpio_out_write(so->pin, default_on);
        so->flags = default_on ? SOF_ON | SOF_DEFAULT_ON : 0;
    }
}
DECL_SHUTDOWN(static_out_shutdown);

#else // !CONFIG_QIDI_BOX_FIXES
#line 291

// The recovered object.  Field offsets: pin at 0x00 (regs 0x00, bit
// 0x04); total size 12.
struct static_out_s {
    struct gpio_out pin;
    // The 4-byte tail the firmware allocates and never uses (point 1
    // above).  Present only so sizeof(struct static_out_s) == 12, the
    // size config_static_out passes to oid_alloc.
    uint8_t unused;
};

// Configure a static output pin.
// Image: 0x08009654, 48 bytes.
//
// Argument order: gpio_out_setup at 0x08009668 and oid_alloc at
// 0x08009672, the same order as upstream config_digital_out; the pin is
// therefore driven to 'value' even if oid_alloc then shuts down.
//
//
void
command_config_static_out(uint32_t *args)
{
    struct gpio_out pin = gpio_out_setup(args[1], !!args[2]);
    struct static_out_s *so = oid_alloc(args[0], command_config_static_out
                                        , sizeof(*so));
    so->pin = pin;
    // args[3] (default_value) and args[4] (max_duration) are parsed by
    // the command dispatcher and then dropped on the floor - see note 2
    // above.  They are not stored and have no effect.
}
DECL_COMMAND(command_config_static_out, "config_static_out oid=%c pin=%u"
             " value=%c default_value=%c max_duration=%u");

// Set a static output pin now.
// Image: 0x08009710, 54 bytes.
//
// args[1] (clock) is accepted and ignored - see note 3 above.  The pin
// changes as soon as this command is parsed, so the host has no way to
// time the change; sending it with a future clock does not delay it.
void
command_queue_static_out(uint32_t *args)
{
    struct static_out_s *so = oid_lookup(args[0], command_config_static_out);
    // No irq_disable: a single BSRR store, which by construction of BSRR
    // cannot disturb the other bits of the same port.
    gpio_out_write(so->pin, !!args[2]);
}
DECL_COMMAND(command_queue_static_out,
             "queue_static_out oid=%c clock=%u on_ticks=%u");

#endif // CONFIG_QIDI_BOX_FIXES
