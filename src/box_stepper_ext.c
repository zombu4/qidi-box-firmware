// QIDI extensions to the Klipper stepper code (recovered from firmware)
//
// Recovered from QD_MAX4_BOX_02.03.01.21_20260124.bin, a Klipper
// micro-controller build for stm32f401xc (CLOCK_FREQ 84000000,
// STEPPER_BOTH_EDGE 1) linked at 0x08008000.  The vendored Klipper tree is
// upstream commit ae227d485cda; the image narrows QIDI's base to the 64
// upstream commits ae227d48..71433b82, which all build the same bytes.
//
// The five commands recovered here exist in no upstream Klipper version;
// they are QIDI's own additions.  They do NOT replace upstream
// src/stepper.c - that file is present in the image unmodified (see the
// struct note below) - they only reach into its 'struct stepper'.  In the
// shipped firmware these functions live in the same translation unit as
// upstream stepper.c (they share its static oid type key and its inlined
// oid_lookup); this file keeps them separate and reaches the type key
// through the non-static symbol command_config_stepper.
//
// Recovered command ids / parser flags (read out of the command table at
// 0x0801122c, records of 16 bytes: {u16 msg_id; u8 num_args; u8 flags;
// u8 num_params; pad; const u8 *param_types; void (*func)(uint32_t*);}):
//   set_last_step_clk   msg_id 33  num_args 2  flags 0  func 0x0800bb9d
//   get_last_step_clk   msg_id 34  num_args 1  flags 0  func 0x0800bb59
//   check_queue_empty   msg_id 35  num_args 1  flags 0  func 0x0800bb09
//   stepper_abort       msg_id 36  num_args 1  flags 0  func 0x0800bd85
//   get_last_step_dir   msg_id 40  num_args 1  flags 0  func 0x08009c21
//                       (declared in klipper/src/stepper.c, not here)
// The four commands left in this file are declared in this source order
// (stepper_abort, check_queue_empty, get_last_step_clk, set_last_step_clk):
// the ids above run the other way because a translation unit's .ctr entries
// come out in reverse of declaration order.
// flags == 0 on all five, i.e. none of them carries HF_IN_SHUTDOWN: the
// command dispatcher rejects all five while the MCU is shut down.

#include "basecmd.h" // oid_lookup, move_queue_pop, move_free
#include "board/gpio.h" // struct gpio_out
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "compiler.h" // container_of
#include "sched.h" // struct timer
#include "stepper.h" // stepper_event
#include "trsync.h" // struct trsync_signal
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#if CONFIG_QIDI_BOX_FIXES
#include "box_fixes.h" // stepper_abort_queue, stepper_set_last_step_time
#endif
#line 44


/****************************************************************
 * The upstream 'struct stepper' these commands operate on
 ****************************************************************/

// All functions in this file operate on upstream src/stepper.c's
// 'struct stepper'.  QIDI added NO fields to it: the firmware's
// command_config_stepper (0x0800a7bc) calls oid_alloc(args[0],
// command_config_stepper, 0x48) and sizeof(struct stepper) for this
// target is exactly 0x48 (72) bytes with the upstream field list, and
// every offset config_stepper writes matches upstream one for one:
//   0x00 time.next          (struct timer)
//   0x04 time.func          <- set to stepper_event_full (0x0800b49c)
//                              unless SF_SINGLE_SCHED is taken
//   0x08 time.waketime
//   0x0c interval
//   0x10 add                (int16_t, 2 bytes of tail padding)
//   0x14 count
//   0x18 next_step_time     <- get/set_last_step_clk act on this word
//   0x1c step_pulse_ticks   <- written from args[4]
//   0x20 step_pin           (struct gpio_out: void *regs; uint32_t bit)
//   0x28 dir_pin            (struct gpio_out)
//   0x30 position           <- written 0xc0000000 == -POSITION_BIAS
//   0x34 mq.first           <- check_queue_empty / stepper_abort
//   0x38 mq.last
//   0x3c stop_signal.next   (struct trsync_signal)
//   0x40 stop_signal.func
//   0x44 flags              <- get_last_step_dir / set_next_step_dir
// So this struct definition is a verbatim copy of the upstream one, kept
// here only so the field offsets this file depends on are documented and
// checkable.  Keeping it in sync with src/stepper.c is mandatory.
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

// Upstream flag bits of stepper.flags (offset 0x44).  Confirmed against
// the image: config_stepper writes 0x04 for invert_step>0 (SF_INVERT_STEP)
// and ORs 0x10 for the single-schedule case (SF_SINGLE_SCHED);
// reset_step_clock (0x0800a768) clears 0x08 (SF_NEED_RESET);
// set_next_step_dir (0x08009bd0) writes bit 1 (SF_NEXT_DIR).
enum {
    SF_LAST_DIR=1<<0, SF_NEXT_DIR=1<<1, SF_INVERT_STEP=1<<2, SF_NEED_RESET=1<<3,
    SF_SINGLE_SCHED=1<<4, SF_HAVE_ADD=1<<5
};

// Upstream's queued move, needed only so stepper_abort can hand the
// nodes it pops back to move_free().
struct stepper_move {
    struct move_node node;
    uint32_t interval;
    int16_t add;
    uint16_t count;
    uint8_t flags;
};

// Upstream src/stepper.c's config command; it doubles as the oid type
// key.  The image confirms every function below compares the oid's type
// word against 0x0800a7bd (command_config_stepper + thumb bit), i.e.
// these commands share the oid namespace of upstream config_stepper and
// are not a separate object type.
void command_config_stepper(uint32_t *args);

// Return the 'struct stepper' for a given stepper oid.  In the image the
// lookup is inlined into each command: oid < oid_count and
// oids[oid].type == command_config_stepper, else shutdown
// "Invalid oid type" (static_string_id 11, via the shared thunk
// oid_lookup.part.0 at 0x08009708).
static struct stepper *
stepper_oid_lookup(uint8_t oid)
{
    return oid_lookup(oid, command_config_stepper);
}


/****************************************************************
 * QIDI additions
 ****************************************************************/

// Abort whatever a stepper is doing and discard its queued moves.
// Image: 0x0800bd84, 88 bytes.
//
// This is a cut-down upstream stepper_stop().  It unschedules the step
// timer, zeroes s->count and returns every queued move to the free list,
// and it stops there.  Compared with upstream stepper_stop it does NOT:
//   - correct s->position for the steps of the loaded move that were
//     never taken (upstream does s->position = -stepper_get_position(s));
//   - set SF_NEED_RESET, or clear SF_LAST_DIR / SF_NEXT_DIR;
//   - zero s->next_step_time and s->time.waketime;
//   - drive dir_pin low or return step_pin to its idle level.
// It is called from command_mcb_auto_abort (0x0800a4c4).
#if CONFIG_QIDI_BOX_FIXES
// Defect F, stepper_abort (DEFECTS.md F; image 0x0800bd84,
// count store at 0x0800bdb6): stock zeroes the count without correcting
// the position.  Fixed: stepper_abort_queue() in stepper.c corrects the
// position, sets both clock fields and frees the queue, with interrupts
// saved and restored.  On a stepper an
// auto-feed drives, the feed is ended first (mcb_preempt_stepper: PREEMPT
// reported, clock and direction given back, object re-armed), so its
// timer does not keep pushing chunks onto the emptied queue; then the
// command does what it always did (queue dropped, clock = now).  Task
// context.
// FW-1: the ownership test and the abort
// are one interrupts-off section, so no feed can take the stepper between
// them.  stepper_abort_queue() saves and restores the interrupt state, so
// interrupts stay off until irq_enable() here.
void
command_stepper_abort(uint32_t *args)
{
    mcb_claim_stepper(args[0]);
    stepper_abort_queue(args[0]);
    irq_enable();
}
#else
#line 145
void
command_stepper_abort(uint32_t *args)
{
    struct stepper *s = stepper_oid_lookup(args[0]);
    // The image tests s for NULL here (cbz r4 at 0x0800bda4) and returns
    // without doing anything.  oid_lookup cannot return NULL once the
    // type word matched, so this branch is unreachable; it is kept
    // because it is in the code.
    if (!s)
        return;
    irqstatus_t flag = irq_save();
    sched_del_timer(&s->time);
    // Zeroing count is what makes the in-progress move stop being
    // reloaded.  Note it is NOT accounted for in s->position, so a later
    // stepper_get_position() over-reports by the number of steps of the
    // loaded move that were never emitted.
    s->count = 0;
    // Return the queued moves to the allocator.  The image inlines this
    // loop at 0x0800bdb8..0x0800bdd0; it writes only mq.first, leaving
    // mq.last pointing at the last freed node.  That stale pointer is
    // harmless: move_queue_push() reassigns both first and last whenever
    // it finds first == NULL, which is now the case.
    while (!move_queue_empty(&s->mq)) {
        struct move_node *mn = move_queue_pop(&s->mq);
        struct stepper_move *m = container_of(mn, struct stepper_move, node);
        move_free(m);
    }
    irq_restore(flag);
}
#endif
#line 174
DECL_COMMAND(command_stepper_abort, "stepper_abort oid=%c");

// Report whether a stepper's pending-move queue is empty.
// Image: 0x0800bb08, 64 bytes.
//
// Note what this does and does not say: it tests only mq.first (offset
// 0x34), i.e. whether any *queued* move is waiting.  It does not look at
// s->count, so empty=1 is reported while the currently loaded move is
// still emitting steps.  "Queue empty" here means "nothing more is
// queued behind the move in progress".
//
// It returns the flag as well as sending it: the image ends with
// "mov r0, r4" (0x0800bb40), r4 holding the flag, after the sendf call.
// The image does not show the declared width of the return type (the
// value is 0 or 1 from clz >> 5); uint8_t is the flag's own type.
// args[0] is read twice, as a byte for the lookup (ldrb r1, [r0, #0] at
// 0x0800bb0c) and as a full word for the report (ldr r1, [r3, #0] at
// 0x0800bb38), so the report is given args[0] itself, not a byte copy.
uint8_t
command_check_queue_empty(uint32_t *args)
{
    struct stepper *s = stepper_oid_lookup(args[0]);
    // The image brackets the single load of mq.first with cpsid i /
    // cpsie i (0x0800bb2a, 0x0800bb34), i.e. a plain
    // irq_disable()/irq_enable() pair and not irq_save()/irq_restore();
    // so calling this from an interrupt would re-enable interrupts.
    // The flag itself is computed as clz(mq.first) >> 5, the compiler's
    // idiom for "== NULL".
#if CONFIG_QIDI_BOX_FIXES
    // Defect F, check_queue_empty (DEFECTS.md F; image
    // 0x0800bb08): stock uses cpsid/cpsie and ignores the loaded move.
    // Fixed: irq_save/irq_restore, and empty means no loaded and no queued
    // move.  Task context.
    irqstatus_t flag = irq_save();
    uint8_t empty = !s->count && move_queue_empty(&s->mq);
    irq_restore(flag);
#else
#line 202
    irq_disable();
    uint8_t empty = move_queue_empty(&s->mq);
    irq_enable();
#endif
#line 205
    sendf("stepper_queue_empty oid=%c empty=%c", args[0], empty);
    return empty;
}
DECL_COMMAND(command_check_queue_empty, "check_queue_empty oid=%c");

// Report the absolute clock the next step of this stepper is timed from.
// Image: 0x0800bb58, 50 bytes.
//
// This reads s->next_step_time (offset 0x18) - the same word upstream
// command_reset_step_clock sets - with interrupts left enabled.  The read
// is a single 32-bit load, so it cannot tear, but it can be a value the
// step interrupt has already moved past by the time the response is sent.
//
// It returns next_step_time as well as sending it: after the sendf call
// the image reloads the word (ldr r0, [r4, #24] at 0x0800bb82) as its
// return value, and box_autofeed.c uses that value (0x0800a41e,
// 0x0800b6c2 call this function; 0x0800b6ce subtracts the returned r0).
// args[0] is loaded once as a full word (ldr r1, [r0, #0] at 0x0800bb5c),
// narrowed for the lookup (uxtb r2, r1 at 0x0800bb60) and passed
// unnarrowed to sendf in r1, so the report is given args[0] itself.
// The return type is int while box_autofeed.c declares uint32_t; that
// mismatch keeps LTO from inlining the call, as the image's "bl" calls
// show (box_autofeed.c, at its declarations, gives the evidence).
int
command_get_last_step_clk(uint32_t *args)
{
    struct stepper *s = stepper_oid_lookup(args[0]);
#if CONFIG_QIDI_BOX_FIXES
    // FW-5: on a single-scheduled (both
    // edge) stepper the next queue_step counts from time.waketime and
    // next_step_time is not advanced, so the reply was stale.
    // stepper_get_last_step_time() reads the field the next move counts
    // from for either kind; for a double-scheduled stepper that is
    // next_step_time, as before.
    (void)s;
    uint32_t clk = stepper_get_last_step_time(args[0]);
    sendf("last_step_clk oid=%c clk=%u", args[0], clk);
    return clk;
#else
#line 232
    sendf("last_step_clk oid=%c clk=%u", args[0], s->next_step_time);
    return s->next_step_time;
#endif
#line 234
}
DECL_COMMAND(command_get_last_step_clk, "get_last_step_clk oid=%c");

// Set the absolute clock the next step of this stepper is timed from.
// Image: 0x0800bb9c, 70 bytes.
//
// This is a deliberately partial version of upstream
// command_reset_step_clock (0x0800a768 in this same image), and the
// differences are the point of the command:
//   - it does NOT shutdown("Can't reset time when stepper active") when
//     s->count != 0, so it may be issued mid-move;
//   - it does NOT also assign s->time.waketime, so the already-scheduled
//     timer keeps its old wake time;
//   - it does NOT clear SF_NEED_RESET, so after a stop the stepper stays
//     in the "discard queued moves" state.
// Consequence worth knowing: this build has STEPPER_BOTH_EDGE=1, so
// HAVE_SINGLE_SCHEDULE is 1 and a stepper configured with
// step_pulse_ticks==0 and invert_step<0 runs with SF_SINGLE_SCHED set.
// In that mode upstream stepper_load_next advances s->time.waketime and
// never reads s->next_step_time, so for such a stepper this command
// changes nothing but what get_last_step_clk reports.
void
command_set_last_step_clk(uint32_t *args)
{
    struct stepper *s = stepper_oid_lookup(args[0]);
#if CONFIG_QIDI_BOX_FIXES
    // Defect F, set_last_step_clk (DEFECTS.md F; image
    // 0x0800bb9c, the two counter reads at 0x0800bbce / 0x0800bbd0): stock
    // writes next_step_time alone, even under a running stepper.  Fixed:
    // stepper_set_last_step_time() sets next_step_time and time.waketime
    // together and refuses (with a warning) while the stepper has moves;
    // the debug reply reads the cycle counter once.  Task context.
    // FW-4: an idle stepper that an
    // auto-feed owns accepted the clock, and the end of the feed then wrote
    // its saved clock over it.  The command is now refused while a feed
    // owns the stepper, with the same warning; the feed keeps running.  The
    // ownership test and the write are one interrupts-off section, so no
    // feed can start between them.  FW-5: the reply reports the clock the
    // next move counts from.
    (void)s;
    irq_disable();
    int refused = mcb_feed_owns(args[0])
                  || stepper_set_last_step_time(args[0], args[1]);
    irq_enable();
    if (refused)
        output("!!warnning:set_last_step_clk refused, stepper busy oid=%c"
               , args[0]);
    uint32_t now = timer_read_time();
    uint32_t next = stepper_get_last_step_time(args[0]);
    sendf("STEP-set_last_step now=%u next_s=%u diff=%i"
          , now, next, next - now);
}
#else
#line 259
    // The image uses mrs/msr primask around the store (irq_save /
    // irq_restore), not the cpsid/cpsie pair used by
    // check_queue_empty - so this one is safe to call with interrupts
    // already disabled.
    irqstatus_t flag = irq_save();
    s->next_step_time = args[1];
    irq_restore(flag);
    // The image reads DWT_CYCCNT (0xe0001004, i.e. timer_read_time())
    // twice - at 0x0800bbce for the reported "now" and again at
    // 0x0800bbd0 for the value subtracted to make "diff" - so there are
    // two timer_read_time() calls below.  The reported diff is therefore
    // not next_s - now but next_s - (now + a few cycles).  The image does
    // not show whether the two reads were intended.
    sendf("STEP-set_last_step now=%u next_s=%u diff=%i"
          , timer_read_time(), s->next_step_time
          , s->next_step_time - timer_read_time());
}
#endif
#line 276
DECL_COMMAND(command_set_last_step_clk,
             "set_last_step_clk oid=%c last_step_clk=%u");
