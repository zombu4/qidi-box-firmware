// MCB (material control box) auto-feed controller.
//
// Recovered from the QIDI MAX4 "BOX" micro-controller image
//   QD_MAX4_BOX_02.03.01.21_20260124.bin
// (Klipper for stm32f401xc, CONFIG_CLOCK_FREQ=84000000, linked at 0x08008000,
// based on one of the 64 upstream Klipper commits ae227d48..71433b82, which
// all build the same bytes; the
// vendored tree is ae227d485cda).  None of the commands or responses
// in this file exist in any upstream Klipper release; the whole module is
// QIDI's own addition.  Every function below is annotated with the image
// address of the code it came from so the source can be re-read against the
// binary.
//
// What the module does: the filament box drives one stepper (an ordinary
// Klipper "config_stepper" oid) to push filament toward the tool head.  The
// host does not stream the moves.  Instead it hands over a complete motion
// profile once (mcb_auto_start: cruise rate, acceleration, step budget), and
// the micro-controller then waits for a limit switch ("limit A", reported to
// it by the host over set_limit_a, not read from a local pin) to go active and
// stable, and only then expands the profile into queue_step() moves and plays
// it out.  When the profile has finished playing it rearms itself and waits
// for the next limit-switch event, so one mcb_auto_start arms an arbitrary
// number of feeds.
//
// Comments beginning "The image does not show" mark places where the machine
// code does not determine the original source.

#include <stdint.h> // uint32_t
#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio_out
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "sched.h" // struct timer
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#if CONFIG_QIDI_BOX_FIXES
#include "board/irq.h" // irq_disable
#include "box_fixes.h" // box_faults, stepper helpers
#endif
#line 34


/****************************************************************
 * Interfaces this module borrows from the (also modified) stepper.c
 ****************************************************************/

// This firmware's src/stepper.c carries four commands that upstream Klipper
// does not have - get_last_step_clk, set_last_step_clk, get_last_step_dir and
// stepper_abort - and this module calls them *as plain C functions*, passing a
// stack-built argument array exactly as command_dispatch() would.  The two
// "get" variants also transmit their normal response when called.  In stock
// that makes every feed send last_step_clk messages from the timer; the
// fixed build calls none of them from the feed and sends one last_step_clk,
// from mcb_auto_start.
#line 47
void command_queue_step(uint32_t *args);
// Three of these declarations do not match their definitions' return types:
// set_next_step_dir is defined void, get_last_step_dir and get_last_step_clk
// int (src/stepper.c, src/qidi/box_stepper_ext.c), and all three are declared
// uint32_t here.  That mismatch is what the image shows.  gcc's LTO marks a
// call through a declaration whose return type differs from the definition's
// as not inlinable, and the image calls all three out of line from every site
// in this module: set_next_step_dir with "bl" at 0x08009c9c, 0x0800b7b6,
// 0x0800b824, 0x0800b910 and 0x080090da, get_last_step_dir at 0x08009c80,
// get_last_step_clk at 0x0800a41e and 0x0800b6c2.  With matching
// declarations gcc 10.3 inlines them (get_last_step_dir and set_next_step_dir
// into mcb_reset_queue, get_last_step_clk into mcb_feed_queue and
// command_mcb_auto_start, which then differ from the image).  The caller
// also re-extends get_last_step_dir's result ("uxtb r0, r0" at 0x08009c92)
// after storing it to saved_dir, so it sees a type wider than a byte.  The
// image does not show which pair of types QIDI wrote.  int against uint32_t
// is used because it is a pair of the same width: gcc then builds without a
// -Wlto-type-mismatch warning, and the out-of-line units compare equal
// (tools/compare_code.py, units 0x08009c20 and 0x0800bb58).
//
// get_last_step_clk does return the step clock in the image: its last
// instructions are "bl command_sendf; ldr r0, [r4, #24]; pop" (0x0800bb7e..
// 0x0800bb84), and mcb_feed_queue uses r0 after the call (0x0800b6ce).
uint32_t command_set_next_step_dir(uint32_t *args);
uint32_t command_get_last_step_clk(uint32_t *args); // returns s->next_step_time
void command_set_last_step_clk(uint32_t *args);
uint32_t command_get_last_step_dir(uint32_t *args);
void command_stepper_abort(uint32_t *args);


/****************************************************************
 * Constants
 ****************************************************************/

// All of these are hard-coded immediates in the image, not DECL_CONSTANTs -
// the data dictionary of this build exports no MCB constant at all.
#define MCB_CLOCK_FREQ      84000000  // == CONFIG_CLOCK_FREQ, literal @0x0800a15c
#define MCB_TICKS_PER_MS    84000     // literal @0x0800b950 (as 83999)
#define MCB_TICKS_PER_US    84        // @0x08009e16
#define MCB_MAX_CHUNKS      1024      // array bound, @0x08009f9e / 0x0800a080
#define MCB_MAX_CHUNK_STEPS 128       // steps per queue_step, @0x0800a086
#define MCB_MIN_CHUNK_STEPS 8         // floor on the same, @0x0800a024
#define MCB_MIN_INTERVAL    8         // ticks, @0x0800a0da (~10.5 Msteps/s)
#define MCB_MAX_INTERVAL    8400000   // ticks, @0x0800a160 (10 steps/s)
#define MCB_CHUNK_TICKS     3360000   // 40ms of ticks, @0x0800a168
#define MCB_START_RATE      1000      // steps/s the ramp starts from, @0x08009ee0
#define MCB_DEFAULT_REST    420000    // 5ms, @0x08009e4c and @0x0800b974
#define MCB_FINISH_TICKS    840000    // 10ms, @0x0800b8e0 and @0x0800a500
#define MCB_HOST_TIMEOUT    420000000 // 5s, @0x0800b978
#define MCB_PRIME_TICKS     840       // 10us lead-in for the first step, @0x0800b606
#define MCB_DEBOUNCE_MS     10        // limit A must be stable this long, @0x0800b74e

// Values of struct mcb_auto.state.  The host sees these raw in MCB_STATE,
// MCB_QUERY and MCB_DONE, so the numbering is part of the protocol.
enum {
    MCB_IDLE = 0,       // not armed; the timer (if any) does nothing
    MCB_ARMED = 1,      // profile loaded, waiting for limit A to go stable
    MCB_RUNNING = 2,    // feeding - chunks are being pushed to the stepper
    MCB_FINISHING = 3,  // all steps queued and played; wait, then report DONE
    MCB_ERROR = 4,      // mcb_auto_start could not build a profile
    MCB_ABORTING = 5,   // mcb_auto_abort while running; wait, then report ABORT
};


/****************************************************************
 * State
 ****************************************************************/

// One expanded piece of the motion profile.  The three fields are exactly the
// three variable arguments of Klipper's queue_step command, so playing a chunk
// is a single queue_step() call.  8 bytes, at offset 0x68 of struct mcb_auto.
struct mcb_chunk {
    uint32_t interval;  // +0x00  first step interval of the chunk, in ticks
    int16_t add;        // +0x04  added to interval after every step
    uint16_t count;     // +0x06  number of steps in the chunk
};

// The per-oid state.  Offsets are the byte offsets the machine code proves;
// oid_alloc() is called with size 0x2070 at 0x08009d96, and the last field
// ends at exactly 0x2070.  Fields marked "unused" are allocated and (some of
// them) zeroed or even transmitted, but no code in the image ever gives them a
// non-zero value - see the notes at each field.
#if CONFIG_QIDI_BOX_FIXES
// Fixed build: the same 0x2070-byte layout.  The per-feed state that stock
// keeps in module globals (E6: saved_step_clk at 0x20000250, saved_dir at
// 0x2000024c, one copy for all oids) and the report and error state of the
// fixes live in bytes stock never uses: 0x12..0x23, 0x2a..0x2b (mcb_config
// clears only 0x28..0x29), 0x58..0x5b and 0x67.  0x30, which stock
// only clears, holds the object's feed pool.
struct mcb_auto {
    struct timer time;          // 0x00 next, 0x04 func, 0x08 waketime
    uint32_t rest_ticks;        // 0x0c  timer period while armed/running
    uint8_t oid;                // 0x10  own oid, echoed in every response
    uint8_t stepper_oid;        // 0x11  oid of the stepper this feeds
    uint8_t saved_dir;          // 0x12  stepper direction before the feed
    uint8_t report;             // 0x13  MCB_REP_* bits for the report task
    uint32_t saved_step_clk;    // 0x14  stepper step clock before the feed
    uint32_t report_steps;      // 0x18  steps for MCB_DONE
    uint32_t report_now;        // 0x1c  now for MCB_ABORT
    uint32_t wait_start;        // 0x20  start of the current bounded wait
    uint8_t polarity;           // 0x24  only ever read, in MCB_CONFIG_STEPPER
    uint8_t pullup;             // 0x25  only ever read, in MCB_CONFIG_STEPPER
    uint8_t limit_a;            // 0x26  limit switch state, pushed by the host
    uint8_t state;              // 0x27  one of the MCB_* states above
    uint8_t last_limit_a;       // 0x28  limit_a as of the previous timer tick
    uint8_t pad_29[1];          // 0x29  (mcb_config clears 0x28 as a halfword)
    // FW-26: pad_29[0] is 1 while a host
    // command has preempted this object's feed and the host drives the
    // enable pin; mcb_auto_abort and mcb_auto_start then leave the pin
    // alone.  Cleared when a feed energises, on host silence, on shutdown
    // and when auto_start sets the pin up.  A preempted object that is
    // aborted while ARMED, or a preempt that ends in IDLE, has no timer, so
    // host silence does not de-energise it: a host disable, shutdown or a
    // later feed does, as for an ordinary stepper_enable output.
    uint16_t err_pending;       // 0x2a  bit n: MCB_ERROR code n to be sent
    uint32_t limit_ms;         // 0x2c  clock at which limit_a took its current
                                //       value (FW-6, see mcb_event_body)
    struct move_pool *pool;     // 0x30  this object's own feed move pool
    uint32_t v;                 // 0x34  requested cruise rate, steps/s
    uint32_t a;                 // 0x38  requested acceleration, steps/s^2 (signed on input)
    uint32_t lmax;              // 0x3c  total steps to feed
    int32_t dir;                // 0x40  >0 selects the forward step direction
    uint32_t steps;             // 0x44  steps queued so far this feed
    uint64_t start_clock;       // 0x48  mcb_clock when the feed started
    uint64_t sched_ticks;       // 0x50  ticks of motion queued so far this feed
    uint16_t err_sent;          // 0x58  bit n: code n sent since mcb_auto_start
    uint8_t feed_flags;         // 0x5a  MCB_F_WAIT, MCB_F_PUSHED, MCB_F_ABORT
    uint8_t owns;               // 0x5b  this object holds the
                                //       stepper's bit in mcb_feed_steppers
    struct gpio_out enable;     // 0x5c  regs, 0x60 bit - stepper enable output
    uint8_t invert;             // 0x64  enable pin is active low
    uint8_t unused_65;          // 0x65  written 0 in five places, never read
    uint8_t queue_done;         // 0x66  the whole profile has been queued
    uint8_t report_limit;       // 0x67  limit_state for MCB_DONE
    struct mcb_chunk chunks[MCB_MAX_CHUNKS]; // 0x68..0x2067
    uint16_t chunk_count;       // 0x2068  chunks built by mcb_auto_start
    uint16_t chunk_read;        // 0x206a  chunks already handed to the stepper
    uint8_t primed;             // 0x206c  the 10us lead-in step was emitted
    uint8_t enable_pin;         // 0x206d  pin number of enable (FW-2)
    uint16_t skip_steps;        // 0x206e  steps already emitted ahead of the profile
};                              // 0x2070
_Static_assert(sizeof(struct mcb_auto) == 0x2070
               , "struct mcb_auto must keep the size oid_alloc gets");
#else
#line 129
struct mcb_auto {
    struct timer time;          // 0x00 next, 0x04 func, 0x08 waketime
    uint32_t rest_ticks;        // 0x0c  timer period while armed/running
    uint8_t oid;                // 0x10  own oid, echoed in every response
    uint8_t stepper_oid;        // 0x11  oid of the stepper this feeds
    // 0x12..0x23 (18 bytes) are allocated and never read or written
    // anywhere in the image.  The image does not show what fields QIDI
    // declared here; one byte array of the same size gives the same layout.
    uint8_t unused_12[0x12];    // 0x12
    uint8_t polarity;           // 0x24  only ever read, in MCB_CONFIG_STEPPER
    uint8_t pullup;             // 0x25  only ever read, in MCB_CONFIG_STEPPER
    uint8_t limit_a;            // 0x26  limit switch state, pushed by the host
    uint8_t state;              // 0x27  one of the MCB_* states above
    uint8_t last_limit_a;       // 0x28  limit_a as of the previous timer tick
    uint8_t pad_29[3];          // 0x29  (mcb_config clears 0x28 as a halfword)
    uint32_t limit_ms;          // 0x2c  ms limit_a has held its current value
    uint32_t unused_30;         // 0x30  cleared by mcb_config(_stepper), never read
    uint32_t v;                 // 0x34  requested cruise rate, steps/s
    uint32_t a;                 // 0x38  requested acceleration, steps/s^2 (signed on input)
    uint32_t lmax;              // 0x3c  total steps to feed
    int32_t dir;                // 0x40  >0 selects the forward step direction
    uint32_t steps;             // 0x44  steps queued so far this feed
    uint64_t start_clock;       // 0x48  mcb_clock when the feed started
    uint64_t sched_ticks;       // 0x50  ticks of motion queued so far this feed
    uint32_t unused_58;         // 0x58  4 bytes of hole; never touched
    struct gpio_out enable;     // 0x5c  regs, 0x60 bit - stepper enable output
    uint8_t invert;             // 0x64  enable pin is active low
    uint8_t unused_65;          // 0x65  written 0 in five places, never read
    uint8_t queue_done;         // 0x66  the whole profile has been queued
    uint8_t pad_67;             // 0x67
    struct mcb_chunk chunks[MCB_MAX_CHUNKS]; // 0x68..0x2067
    uint16_t chunk_count;       // 0x2068  chunks built by mcb_auto_start
    uint16_t chunk_read;        // 0x206a  chunks already handed to the stepper
    uint8_t primed;             // 0x206c  the 10us lead-in step was emitted
    uint8_t pad_206d;           // 0x206d
    uint16_t skip_steps;        // 0x206e  steps already emitted ahead of the profile
};                              // 0x2070
#endif
#line 166

// Module-wide (not per-oid) scratch.  Note that there is one copy of each, so
// a second MCB oid would overwrite the first one's saved stepper state.
#if CONFIG_QIDI_BOX_FIXES
// E6: saved_step_clk and saved_dir are per-object fields in the fixed
// build (struct mcb_auto, 0x12 and 0x14).
#else
#line 169
static uint32_t saved_step_clk;  // 0x20000250 stepper next_step_time before the feed
static uint8_t saved_dir;        // 0x2000024c stepper direction flag before the feed
#endif
#line 171
static uint64_t mcb_clock;           // 0x200003b0 monotonic 64-bit tick count
static uint32_t mcb_clock_last;      // 0x200003b8 last sample folded into mcb_clock

// Written by the USB receive path every time a well-formed, in-sequence
// message block from the host has been dispatched, and read here only, as a
// "host is still talking to us" watchdog.
//
// The store is at 0x0800f63e: "ldr r2, [r2, #4]" with r2 = 0xe0001000 reads
// DWT->CYCCNT and "str r2, [r3]" puts it here, immediately after the ack that
// command_sendf emits at 0x0800f634.  Blocks with a bad CRC, a bad length or
// the wrong sequence number never reach it.  That address is inside the
// function at 0x0800f340, which is upstream's usb_bulk_out_task with
// command_find_and_dispatch() inlined into it.  The source has the store in
// command_find_and_dispatch() in src/command.c: written there the unit
// builds to the image's 306 instructions, written in usb_bulk_out_task it
// does not (src/command.c gives the differences).
//
// The declaration belongs in a header shared with src/command.c.  No such
// header exists in the tree, so command.c declares it extern locally.
//
// The only reader is mcb_task's host-silence test: the literal 0x200003bc
// occurs at exactly two places in the image, 0x0800b958 (this module) and
// 0x0800f690 (the store above), and no movw/movt pair builds the address.
uint32_t mcb_host_last_clock;        // 0x200003bc
#if CONFIG_QIDI_BOX_FIXES


/****************************************************************
 * Fixed build: feed ownership, reports and error codes
 ****************************************************************/

// Defects A, E and O (DEFECTS.md A and E; mcb_event at image
// 0x0800b718 sends MCB_STATE, MCB_DONE and MCB_ABORT, and through
// get_last_step_clk / set_last_step_clk their responses, from the SysTick
// timer).  Fixed: the timer only records what happened (m->report,
// m->err_pending) and wakes mcb_report_task, which sends from task context
// with the stock formats; MCB_ERROR codes report
// every auto-feed recovery, each code at most once per mcb_auto_start.
#define MCB_RESERVED_SLOTS 32         // entries of one feed's own move pool
// F6 (2026-12-07): one chunk per timer tick, as stock (mcb_feed_queue's
// stock arm returns after its one command_queue_step, image 0x0800b64e /
// 0x0800b698..0x0800b6a8).  F5 pushed up to 16, so a feed reached the
// host's v (v_feed 100 mm/s) where stock is held to 128 steps per period
// (8.4 ms with the host's default_ticks 8400: 64.8 mm/s); the Box then
// pulled filament 1.5x faster than the extruder the host matches to it.
#define MCB_PUSH_MAX       1          // chunks pushed per timer tick
#define MCB_EDGE_MAX_RATE  (MCB_CLOCK_FREQ / 175) // 175 ticks: shortest step interval, stepper.c
// FW-8: longest timer period mcb_query may
// set, 1 s.  args[2] * MCB_TICKS_PER_US wrapped 32 bits above 51130563 us,
// and a period of 2^31 ticks or more breaks the signed timer comparison.
// 1 s is far above the host's 8400 us, below the 5 s host-silence timeout
// that is tested once per tick, and keeps mcb_clock's 32-bit fold valid.
#define MCB_MAX_REST       MCB_CLOCK_FREQ
#define MCB_WAIT_TICKS     (2 * MCB_CLOCK_FREQ)   // bound of the ARMED start wait
// The FINISHING / ABORTING bound is its own
// constant.  The two waits are unrelated and had only shared a name: the
// ARMED wait at mcb_event's MCB_ARMED case decides how long a start waits
// before it reports BUSY or NOPOOL and nothing is thrown away when it
// expires, while this one is the point at which steps still queued on the
// stepper are dropped.  A feed keeps at most MCB_RESERVED_SLOTS chunks of
// MCB_CHUNK_TICKS queued, about 1.28 s of motion, so 10 s expires only on a
// stepper that is genuinely stuck and never on one that is merely slow -
// so no change here can cut a print short.
// Each wait has its own wait_start, set when its state is entered, so the
// two bounds are independent.
#define MCB_FINISH_WAIT_TICKS (10 * MCB_CLOCK_FREQ)
// MCB_REP_IDLE reports the disarm by host silence (MCB_STATE 0).
// MCB_REP_ARMED is the MCB_STATE 1 of
// mcb_auto_start and of a re-arm after a preempt, sent by the report task
// so it keeps its place in the report order.
// MCB_F_NOPOOL marks a tick whose push found the feed pool empty
// (F5 read it so the next load onto an idle stepper was not also reported
// as STARVED; F6 raises no STARVED, so it is only state, readable with
// debug_read, cleared by the next successful push).
enum { MCB_REP_RUNNING = 1, MCB_REP_DONE = 2, MCB_REP_ABORT = 4, MCB_REP_STATE4 = 8
       , MCB_REP_IDLE = 16, MCB_REP_ARMED = 32 };
// MCB_F_HOLD is set when a host command preempted the feed;
// the re-armed object starts no feed until limit A has gone inactive once
// (or the host sends mcb_auto_start), so no feed runs in the gaps between
// the host's own moves of that stepper.
enum { MCB_F_WAIT = 1, MCB_F_PUSHED = 2, MCB_F_ABORT = 4, MCB_F_NOPOOL = 8
       , MCB_F_HOLD = 16 };

static struct task_wake mcb_report_wake;
// Bit oid & 31 of word oid >> 5: stepper oid is driven by a feed (every
// uint8_t oid, not only 0..31).
uint32_t mcb_feed_steppers[8];

// Queue a state report for the report task.  Timer or task context.
// The read-modify-write runs under irq_save, so a task
// caller cannot lose a bit the timer sets between its load and its store.
static void
mcb_report(struct mcb_auto *m, uint8_t what)
{
    irqstatus_t flag = irq_save();
    m->report |= what;
    irq_restore(flag);
    sched_wake_task(&mcb_report_wake);
}

// Queue an MCB_ERROR for the report task; each code once per mcb_auto_start.
// Every occurrence is counted.  Timer or task context.
static void
mcb_error(struct mcb_auto *m, uint8_t code)
{
    box_faults.mcb[code]++;
    uint16_t bit = 1 << code;
    if (m->err_sent & bit)
        return;
    m->err_sent |= bit;
    m->err_pending |= bit;
    sched_wake_task(&mcb_report_wake);
}

// Mark the feed stepper as owned (own != 0) or released, for the host
// stepper commands in stepper.c and box_stepper_ext.c, which end a feed
// on a stepper it owns (mcb_feed_owns).  Task or timer context.
//
// The read-modify-write of mcb_feed_steppers runs under
// irq_save, because task callers (command_mcb_config_stepper and
// command_mcb_auto_start through mcb_stop_feed) run with interrupts on,
// and another MCB object's timer may change a different bit in between.
// Every oid has its bit (no "< 32" test).
// m->owns records that this object holds the bit, so mcb_stop_feed
// never releases a stepper on behalf of another object bound to it.
static void
mcb_own_stepper(struct mcb_auto *m, int own)
{
    uint8_t oid = m->stepper_oid;
    uint32_t bit = 1u << (oid & 31);
    irqstatus_t flag = irq_save();
    if (own)
        mcb_feed_steppers[oid >> 5] |= bit;
    else
        mcb_feed_steppers[oid >> 5] &= ~bit;
    m->owns = own != 0;
    irq_restore(flag);
}

// Take back the steps stepper_abort_queue dropped from the steps this feed
// counted, so MCB_DONE and MCB_QUERY report only steps that were handed to
// the stepper and not dropped.  Timer or task context,
// with the object's timer out of the list or running.
static void
mcb_drop_queue(struct mcb_auto *m)
{
    uint32_t dropped = stepper_abort_queue(m->stepper_oid);
    m->steps -= dropped < m->steps ? dropped : m->steps;
}

// FW-2: two objects may be started with the
// same enable pin, and the end or the start of one switched that pin off
// under the running feed of the other.  The helpers below look for such a
// user before the pin is driven to its disabled level.
void command_mcb_config(uint32_t *args);

// Another object that owns its stepper (a feed in progress) and drives it
// through this pin, or NULL.  Caller has interrupts off.
static struct mcb_auto *
mcb_enable_user(struct mcb_auto *m, uint32_t pin)
{
    uint8_t i;
    struct mcb_auto *o;
    foreach_oid(i, o, command_mcb_config)
        if (o != m && o->owns && o->enable.regs && o->enable_pin == pin)
            return o;
    return NULL;
}

// Switch this object's enable output off unless another feed is using the
// pin.  The test and the write are one interrupts-off section, so no other
// object's timer can start a feed between them.  Timer or task context.
static void
mcb_deenergise(struct mcb_auto *m)
{
    irqstatus_t flag = irq_save();
    if (m->enable.regs && !mcb_enable_user(m, m->enable_pin))
        gpio_out_write(m->enable, m->invert);
    irq_restore(flag);
}

// End the current feed: drop its queued steps, give the stepper back with
// the clock and direction it had before the feed, and de-energise when
// deenergise is non-zero. Callers hold the timer out of the list or run
// inside it.
//
// A feed ended by a host stepper command
// (mcb_preempt_stepper) passes deenergise = 0.  The enable output is the
// slot's stepper enable pin, which the host also drives, and the host's
// own move follows at once; switching the driver off would make that move
// run with the driver off while the host believes it is on.  The pin is
// then left as the feed (or the host, since) set it.  Every other caller
// (mcb_config_stepper, mcb_auto_start, host silence) de-energises.
static void
mcb_stop_feed(struct mcb_auto *m, int deenergise)
{
    uint8_t s = m->state;
    // A feed owns the stepper from mcb_reset_queue on, which runs while the
    // state is still ARMED; a discard at that point must give the stepper
    // back as well, so ownership is tested, not only the state.  It is
    // this object's own ownership (m->owns), not the stepper's bit,
    // which another object bound to the same stepper may hold.
    if (m->owns || s == MCB_RUNNING || s == MCB_FINISHING
        || s == MCB_ABORTING) {
        // The queue is aborted and the clock restored only
        // when the lead-in step was pushed (m->primed); no chunk is pushed
        // before it.  Without it the feed queued nothing, and an abort
        // would overwrite the host's step clock with now and free moves
        // the host queued itself.  Direction and ownership are given back
        // in either case.
        if (m->primed) {
            mcb_drop_queue(m);
            stepper_set_last_step_time(m->stepper_oid, m->saved_step_clk);
        }
        stepper_set_next_dir(m->stepper_oid, m->saved_dir);
        mcb_own_stepper(m, 0);
    }
    if (deenergise)
        mcb_deenergise(m);                // FW-2: not under another feed
}

// FW-3: stepper_stop() (a trsync stop) has
// dropped 'dropped' steps of 'stepper'; the feed that owns it takes them out
// of its count, as mcb_drop_queue does for an abort.  After the stop the
// stepper waits for reset_step_clock, so later pushes are refused and not
// counted.  Interrupts are off.
void
mcb_steps_dropped(const void *stepper, uint32_t dropped)
{
    uint8_t i;
    struct mcb_auto *m;
    if (!dropped)
        return;
    foreach_oid(i, m, command_mcb_config)
        if (m->owns && stepper_oid_is(m->stepper_oid, stepper))
            m->steps -= dropped < m->steps ? dropped : m->steps;
}

// The feed has ended: report DONE with the limit level of this moment, the
// statement where stock reads m->limit_a for MCB_DONE.
static void
mcb_done(struct mcb_auto *m)
{
    m->report_steps = m->steps;
    m->report_limit = m->limit_a;
    mcb_report(m, MCB_REP_DONE);
}
#endif
#line 195


/****************************************************************
 * Stepper hand-off
 ****************************************************************/

// Recovered from mcb_reset_queue @0x08009c5c.
// Rewind the feed so that the profile in m->chunks can be played from the
// start, and point the stepper at the requested direction.  The stepper's
// direction flag before we touch it is stashed in saved_dir so that the
// end of the feed can put it back the way the host left it.
//
// noinline: the image keeps this as a function of its own, called with "bl"
// from both sites in mcb_event (0x0800b896 and 0x0800b94a).  Built without
// the attribute, gcc 10.3 inlines this same body into mcb_event at both sites
// (its inline report gives a net size change of +13 and -9).  The image shows
// that inlining did not happen; it does not show whether QIDI's source said
// noinline or prevented it some other way.
#if CONFIG_QIDI_BOX_FIXES
// Defects E6 and O (mcb_reset_queue, image 0x08009c5c; saved_dir global
// at 0x2000024c; get_last_step_dir / set_next_step_dir called as command
// handlers).  Fixed: the direction is saved in the object, and read and
// set through the interrupt-safe stepper helpers, which send nothing.  The
// direction is still changed only when it differs (stock logic).  Timer
// context.
static void
mcb_reset_queue(struct mcb_auto *m)
{
    m->steps = 0;
    m->unused_65 = 0;
    m->chunk_read = 0;
    m->primed = 0;
    m->skip_steps = 0;
    m->saved_dir = stepper_get_next_dir(m->stepper_oid);
    if ((m->dir > 0) != m->saved_dir)
        stepper_set_next_dir(m->stepper_oid, m->dir > 0);
}
#else
#line 213
static noinline void
mcb_reset_queue(struct mcb_auto *m)
{
    uint32_t args[2];

    m->steps = 0;
    m->unused_65 = 0;
    m->chunk_read = 0;
    m->primed = 0;
    m->skip_steps = 0;

    args[0] = m->stepper_oid;
    saved_dir = command_get_last_step_dir(args);
    // Only poke the stepper when the direction actually has to change; a
    // redundant set_next_step_dir would make queue_step() insert a direction
    // change step into the move queue.  The test reads m->dir (0x08009c84,
    // after the call) and args[1] is written only inside the branch: the store
    // "str r3, [sp, #4]" at 0x08009c9a follows the "beq" at 0x08009c96.
    if ((m->dir > 0) != saved_dir) {
        args[1] = m->dir > 0;
        command_set_next_step_dir(args);
    }
    // chunk_read is stored as zero a second time here: "strh.w r3, [r5,
    // #106]" at 0x08009ca2, after the first store at 0x08009c6e.
    m->chunk_read = 0;
}
#endif
#line 239

// Recovered from mcb_feed_queue @0x0800b5cc.
// Hand *one* chunk of the profile to the stepper, and keep the running total
// of motion time (m->sched_ticks) and steps (m->steps) in step with it.
// Called once per timer tick while running, so the stepper's move queue runs
// ahead of real time - a 40ms chunk every 5ms - and the whole profile ends up
// in the move queue long before it has played out.
// Sets m->queue_done when the last chunk is gone.
#if CONFIG_QIDI_BOX_FIXES
// Defects A and V (DEFECTS.md A; mcb_feed_queue, image
// 0x0800b5cc, over-credit after a refused queue_step at 0x0800b52a): stock
// pushes one chunk per tick through command_queue_step, from the timer,
// outside the host's move budget, and credits the chunk even when no
// entry was free.  Fixed: one queue-depth walk per tick, then chunks are
// pushed while the stepper's queue holds fewer than MCB_RESERVED_SLOTS
// waiting moves, at most MCB_PUSH_MAX per tick, through
// stepper_queue_step_try (never waits, never sends), each with an entry
// of the object's own move pool (v3-1).  The depth counts every waiting
// move of the stepper, so the feed never holds more than its
// MCB_RESERVED_SLOTS pool entries.  sched_ticks, steps, skip_steps and
// chunk_read change only after a successful push; a refused chunk is
// offered again on the next tick.  F6: with one chunk per tick, as stock,
// the stepper runs dry between ticks whenever a chunk plays out in less
// than one period; that is stock's supply rate, not a fault, so it is not
// reported (MCB_E_STARVED keeps its number and is no longer raised).
//
// A chunk the stepper discards because it waits for
// reset_step_clock (SF_NEED_RESET; stepper_queue_step_try returns -2)
// is credited as a pushed chunk, as stock does: stock's
// command_queue_step frees such a move silently and mcb_feed_queue
// credits sched_ticks, steps and chunk_read anyway, so the feed runs its
// timing, reaches FINISHING and sends MCB_DONE.  The fixed build keeps
// that, and reports the condition as MCB_ERROR DISCARD (mcb_error sends
// each code once per mcb_auto_start and counts every occurrence).  Only
// -1 (feed pool empty) leaves the chunk to be offered again on the next
// tick.  A feed starts only with its whole pool free
// and never holds more entries than the pool has, so -1 means a defect;
// it is reported as MCB_ERROR NOPOOL and counted, never a silent wait.
// -3 (count 0, nothing queued) has
// its own path: the chunk is skipped (it holds no step) and reported as
// MCB_ERROR PROFILE, never as DISCARD and never retried.  The profile
// builder emits no 0-count chunk, so this path is a guard.
// Before a chunk is loaded onto a stepper that
// ran dry, the stepper's clock is moved to now (stepper_retime_idle).
// Timer context.
static void
mcb_feed_queue(struct mcb_auto *m)
{
    uint_fast16_t depth = stepper_queue_depth(m->stepper_oid
                                              , MCB_RESERVED_SLOTS);
    uint_fast8_t pushes = 0;
    while (m->chunk_read < m->chunk_count) {
        if (depth >= MCB_RESERVED_SLOTS || pushes >= MCB_PUSH_MAX)
            return;
        struct mcb_chunk *c = &m->chunks[m->chunk_read];
        uint16_t count = c->count;
        int ret;
        if (!m->sched_ticks && !m->primed) {
            // One step MCB_PRIME_TICKS from now, counted from the stepper's
            // real last step time.
            uint32_t clk = stepper_get_last_step_time(m->stepper_oid);
            uint32_t delta = (timer_read_time() + MCB_PRIME_TICKS) - clk;
            if (!delta)
                delta = MCB_PRIME_TICKS;
            // count 1, so -3 (count 0) cannot come back here
            ret = stepper_queue_step_try(m->pool, m->stepper_oid, delta
                                         , 1, 0);
            if (ret == -1) {
                // feed pool empty: reported, retried on the next tick
                m->feed_flags |= MCB_F_NOPOOL;
                mcb_error(m, MCB_E_NOPOOL);
                return;
            }
            if (ret == -2)
                // dropped by the stepper; not counted
                mcb_error(m, MCB_E_DISCARD);
            else
                depth++;                  // the step is in the queue
            m->saved_step_clk = clk;
            m->sched_ticks += MCB_PRIME_TICKS;
            // A step the stepper refused never
            // moved the motor, so it is not counted.  sched_ticks above
            // still advances, so the feed's timeline and the FINISHING
            // bound stay in step with the motion that did happen, and
            // MCB_ERROR DISCARD is still reported either way.  This makes
            // the two push paths agree with mcb_drop_queue, which already
            // subtracts the steps it drops.  Safe to change because the
            // host reads this counter nowhere: box_autofeed.so's string
            // table has no "steps" entry for MCB_DONE and no "cycle" for
            // MCB_QUERY's steps_cycle.
            if (ret != -2)
                m->steps += 1;
            m->primed = 1;
            m->skip_steps = 1;
            m->feed_flags = (m->feed_flags | MCB_F_PUSHED) & ~MCB_F_NOPOOL;
            pushes++;
            continue;
        }
        uint16_t skip = m->skip_steps;
        if (skip >= count) {
            // whole chunk already emitted ahead of the profile (stock :339-340)
            m->chunk_read++;
            m->skip_steps = skip - count;
            continue;
        }
        count -= skip;
        // The stepper ran dry
        // after an earlier push (between ticks, or after an empty pool).  The chunk
        // would count from the stale last step time and its overdue steps
        // would fire back to back, so the step clock is moved to now first,
        // and the feed's timeline moves by the same gap so the FINISHING
        // time stays in step with the motion.  stepper_retime_idle does
        // nothing on a busy stepper or on one that waits for
        // reset_step_clock (a DISCARD), and measures the gap unsigned: the
        // timer pushes on every tick, so an idle gap is about one period
        // plus the dispatch lateness, far below the 2^32-tick range.
        // saved_step_clk (the clock restored at the end) is untouched.
        if (m->feed_flags & MCB_F_PUSHED)
            m->start_clock += stepper_retime_idle(m->stepper_oid
                                                  , timer_read_time());
        // FW-7: with 'skip' steps of this
        // chunk already emitted (the lead-in step), the first step queued
        // here is step 'skip' of the chunk, timed at interval + skip*add
        // (stepper_load_next adds 'add' after every step).  The remainder
        // starts there, so it ends on the chunk's own end interval; it lies
        // between the chunk's start and end, inside the fit's limits.  With
        // add == 0 it equals c->interval.
        uint32_t interval = c->interval + (int32_t)c->add * skip;
        ret = stepper_queue_step_try(m->pool, m->stepper_oid, interval
                                     , count, c->add);
        if (ret == -3) {
            // a 0-count chunk holds no step; skipped
            mcb_error(m, MCB_E_PROFILE);
            m->skip_steps = 0;
            m->chunk_read++;
            continue;
        }
        if (ret == -1) {
            // feed pool empty: reported, retried on the next tick
            m->feed_flags |= MCB_F_NOPOOL;
            mcb_error(m, MCB_E_NOPOOL);
            return;
        }
        if (ret == -2)
            // dropped by the stepper; not counted
            mcb_error(m, MCB_E_DISCARD);
        else
            depth++;                      // the chunk is in the queue
        m->feed_flags = (m->feed_flags | MCB_F_PUSHED) & ~MCB_F_NOPOOL;
        m->skip_steps = 0;
        m->sched_ticks += (uint64_t)interval * count
                          + (int64_t)c->add * count * (count - 1) / 2;
        // As for the lead-in step above, a chunk
        // the stepper refused is not counted.
        if (ret != -2)
            m->steps += count;
        m->chunk_read++;
        pushes++;
    }
    m->queue_done = 1;
}
#else
#line 247
static void
mcb_feed_queue(struct mcb_auto *m)
{
    // The loop re-reads m->chunk_read for its index and test: the image
    // carries the index as chunk_read + 1 in a register (0x0800b5e4) and
    // stores it back to chunk_read only on the skip path (0x0800b600).
    //
    // Written as a test followed by a do/while, not as a while loop: the
    // image compares chunk_read against chunk_count before the loop ("cmp
    // r2, r0" at 0x0800b5de, chunk_read first) but chunk_count against the
    // incremented index at the latch ("cmp r0, r1" at 0x0800b5fe, chunk_count
    // first).  gcc orders the two operands of such a compare by the internal
    // numbering of the values; a while loop builds the latch compare with the
    // index first, the do/while with chunk_count first as in the image.  The
    // branch-expect hint keeps the loop body directly after the test, where
    // the image has it (0x0800b5e4 follows the "bcs" at 0x0800b5e2); written
    // without it the build moves the loop and differs in 21 more
    // instructions (tools/compare_code.py).  The image does not show how QIDI
    // spelled the loop.
    if (likely(m->chunk_read < m->chunk_count)) do {
        struct mcb_chunk *c = &m->chunks[m->chunk_read];
        // uint16_t count: the chunk's step count is multiplied with "smull"
        // (0x0800b654), a signed 32x32 product, so it is a promoted 16-bit
        // value rather than a uint32_t.
        uint16_t count = c->count;
        uint32_t interval = c->interval;
        int16_t add = c->add;
        uint32_t now = timer_read_time();
        uint32_t args[4], skip, clk, delta;
        uint8_t primed;

        // m->primed is read into a local before the call and the local is
        // passed as 'add': the image spills it ("str r3, [sp, #4]" at
        // 0x0800b6bc) and reloads it after command_get_last_step_clk
        // (0x0800b6c6) instead of reading the field again.
        if (!m->sched_ticks && !(primed = m->primed)) {
            // Very first step of a feed.  The stepper's move queue is
            // relative to its own next_step_time, which may be far in the
            // past, so a single lead-in step is queued 10us from now to drag
            // next_step_time up to the present.  The old value is saved so
            // the end of the feed can restore it.  The interval is built in a
            // local and stored once ("str r3, [sp, #12]" at 0x0800b6d6, after
            // the "it eq; moveq" at 0x0800b6d0), and saved_step_clk is
            // written after it (0x0800b6de).
            args[0] = m->stepper_oid;
            clk = command_get_last_step_clk(args);
            args[3] = primed;
            delta = (now + MCB_PRIME_TICKS) - clk;
            if (!delta)
                delta = MCB_PRIME_TICKS;
            args[1] = delta;
            saved_step_clk = clk;
            args[0] = m->stepper_oid;
            args[2] = 1;
            command_queue_step(args);
            m->sched_ticks += MCB_PRIME_TICKS;
            m->steps += 1;
            m->primed = 1;
            // That step belongs to the profile, so the first profile step
            // must not be emitted twice.
            m->skip_steps = 1;
            return;
        }

        // A chunk the lead-in has already covered entirely is dropped and
        // the loop moves on; the image places that path at the loop's
        // latch (0x0800b5fa..0x0800b60a) and the partial-skip path out of
        // line (0x0800b6ae), which is this nesting.
        skip = m->skip_steps;
        if (!skip || skip < count) {
            if (skip) {
                count -= skip;
                m->skip_steps = 0;
            }
            args[0] = m->stepper_oid;
            args[1] = interval;
            args[2] = count;
            args[3] = (uint16_t)add;
            command_queue_step(args);

            // Total ticks the chunk occupies: count intervals plus the
            // accumulated 'add' term, add*(0+1+...+(count-1)).  steps is
            // updated before chunk_read: the image stores 0x44 (0x0800b69a)
            // ahead of 0x206a (0x0800b69c).
            m->sched_ticks += (uint64_t)interval * count
                              + (int64_t)add * count * (count - 1) / 2;
            m->steps += count;
            m->chunk_read++;
            if (m->chunk_read < m->chunk_count)
                return;
            break;
        }
        m->chunk_read++;
        m->skip_steps = skip - count;
    } while (m->chunk_read < m->chunk_count); // latch: 0x0800b5fe..0x0800b608
    m->queue_done = 1;
}
#endif
#line 344


/****************************************************************
 * Timer
 ****************************************************************/

// Recovered from mcb_event @0x0800b718.
// The module's only timer.  It is armed by mcb_auto_start() (never by
// mcb_query(), see there) and runs every m->rest_ticks ticks for as long as
// the oid is armed, running or finishing.  It does four things: debounce the
// host-reported limit switch, watch for the host going quiet, advance the
// state machine, and keep feeding the stepper.
#if CONFIG_QIDI_BOX_FIXES
// Defects E, O and A (DEFECTS.md E; mcb_event, image
// 0x0800b718).  Stock sends from this timer (O), restores the stepper
// clock in FINISHING while steps may still run (E9), leaves steps queued
// and calls gpio_out_write on a NULL pin after a host timeout (E5), and
// keeps one global saved state (E6).  Fixed:
//  - nothing is sent here; reports and MCB_ERROR codes go to
//    mcb_report_task;
//  - a feed starts only on an idle stepper and only with its whole move
//    pool free; a start that waits 2 s with limit A
//    stable reports BUSY (stepper busy) or NOPOOL (pool not yet full), and
//    the start is re-checked every tick;
//  - FINISHING and ABORTING wait until the stepper is idle before the
//    clock restore, at most 2 s; the restore is tried on every tick, also
//    after the bound; a feed still busy at the bound has its
//    remaining steps dropped, the clock restored, and sends DONE after
//    MCB_ERROR FINISH;
//  - a host timeout stops the feed (queued steps dropped, stepper given
//    back, de-energised) and reports HOST and MCB_STATE 0, armed or
//    active;
//  - a chunk the stepper discards (SF_NEED_RESET) is credited as in
//    stock, so the feed still ends with MCB_DONE; it is reported once as
//    MCB_ERROR DISCARD;
//  - a DONE or ABORT is not overwritten while the previous one is unsent,
//    and is not queued while this feed's RUNNING (or the ARMED before it)
//    is unsent, so the reports leave in
//    event order.
// MCB_DONE is still sent exactly once per completed feed, with limit_state
// read at the FINISHING->ARMED transition as in stock.  Debounce and clock
// fold are the stock ones.  Timer context (SysTick).
static uint_fast8_t
mcb_event_body(struct mcb_auto *m)
{
    uint32_t rest = m->rest_ticks, now;
    uint8_t limit;
    int limit_stable;

    // FW-6: the debounce added a rounded
    // number of milliseconds per tick (5 for any period below 1 ms), so
    // short periods started a feed well before MCB_DEBOUNCE_MS.  limit_ms
    // now holds the clock at which the level was first seen, and the real
    // elapsed time is compared.  While the level holds, the stamp is pulled
    // along at 'hold' behind now, so the unsigned difference cannot wrap on
    // a ticking timer.
    limit = m->limit_a;
    uint32_t sample = timer_read_time();
    uint32_t hold = MCB_DEBOUNCE_MS * MCB_TICKS_PER_MS;
    if (m->last_limit_a != limit) {
        m->limit_ms = sample;
        m->last_limit_a = limit;
    } else if (sample - m->limit_ms >= hold) {
        m->limit_ms = sample - hold;
    }
    limit_stable = limit && sample - m->limit_ms >= hold;

    if (mcb_host_last_clock
        && timer_is_before(mcb_host_last_clock + MCB_HOST_TIMEOUT
                           , timer_read_time())) {
        // Every disarm by host silence is reported, armed
        // or active: MCB_ERROR HOST, then MCB_STATE 0.  The disarm itself is
        // stock's: staying armed would let a stale limit_a start a feed the
        // next host session never asked for.  The timer never runs in IDLE.
        mcb_error(m, MCB_E_HOST);
        mcb_report(m, MCB_REP_IDLE);
        // FW-26: a silent host no longer
        // drives the pin
        m->pad_29[0] = 0;
        mcb_stop_feed(m, 1);
        m->state = MCB_IDLE;
        return SF_DONE;
    }

    now = timer_read_time();
    mcb_clock += now - mcb_clock_last;
    mcb_clock_last = now;

    switch (m->state) {
    case MCB_ARMED:
        // Limit A inactive ends the hold of a preempt.
        if (!limit)
            m->feed_flags &= ~MCB_F_HOLD;
        if (!limit_stable) {
            m->feed_flags &= ~MCB_F_WAIT;
            break;
        }
        if (m->feed_flags & MCB_F_HOLD)
            break;
        // The previous feed's RUNNING, DONE or
        // ABORT not sent yet; the next RUNNING waits for them (FINISHING
        // applies the same rule to DONE), so no report overtakes another.
        if (m->report & (MCB_REP_RUNNING | MCB_REP_DONE | MCB_REP_ABORT))
            break;
        // A stepper another MCB object bound to the same
        // oid drives counts as busy, so two feeds never share one stepper
        // and its single ownership bit.
        // FW-27: a running feed that drives
        // this enable pin with the other polarity counts as busy; starting
        // would switch its driver off while its steps continue.  This gate
        // is the only way to ownership, so all owners of a pin have one
        // polarity and the first owner found is enough.
        irqstatus_t pf = irq_save();
        struct mcb_auto *u = m->enable.regs
            ? mcb_enable_user(m, m->enable_pin) : NULL;
        int opposed = u && !u->invert != !m->invert;
        irq_restore(pf);
        int stepper_busy = !stepper_is_idle(m->stepper_oid)
                           || mcb_feed_owns(m->stepper_oid) || opposed;
        if (stepper_busy || !move_pool_full(m->pool)) {
            // A feed starts only on an idle stepper: its clock restore and
            // its queue accounting both rely on that.  And only
            // with its whole move pool free, so a running feed can never
            // find the pool empty; entries an earlier feed left queued on
            // another stepper (a FINISH that ran into its bound, then
            // mcb_config_stepper) play out and come back first.
            uint32_t t_now = timer_read_time();
            if (!(m->feed_flags & MCB_F_WAIT)) {
                m->feed_flags |= MCB_F_WAIT;
                m->wait_start = t_now;
            } else if (!timer_is_before(t_now, m->wait_start + MCB_WAIT_TICKS)) {
                mcb_error(m, stepper_busy ? MCB_E_BUSY : MCB_E_NOPOOL);
            }
            break;
        }
        m->feed_flags = 0;
        m->queue_done = 0;
        m->steps = 0;
        m->unused_65 = 0;
        mcb_clock_last = timer_read_time();
        mcb_clock += mcb_clock_last - now;
        m->sched_ticks = 0;
        m->start_clock = mcb_clock;
        gpio_out_write(m->enable, !m->invert); // energise
        // FW-26: the pin is the feed's again
        m->pad_29[0] = 0;
        mcb_reset_queue(m);
        mcb_own_stepper(m, 1);
        mcb_feed_queue(m);
        m->state = MCB_RUNNING;
        mcb_report(m, MCB_REP_RUNNING);
        rest = m->rest_ticks;
        break;
    case MCB_RUNNING:
        if (m->v && mcb_clock - m->start_clock >= m->sched_ticks
            && m->queue_done) {
            m->state = MCB_FINISHING;
            m->wait_start = timer_read_time();
            m->time.waketime = m->wait_start + MCB_FINISH_TICKS;
            return SF_RESCHEDULE;
        }
        mcb_feed_queue(m);
        rest = m->rest_ticks;
        break;
    case MCB_FINISHING:
    case MCB_ABORTING: {
        uint32_t t_now = timer_read_time();
        int late = !timer_is_before(t_now, m->wait_start
                                           + MCB_FINISH_WAIT_TICKS);
        // This feed's RUNNING (or the ARMED before it) not
        // sent yet also holds the DONE / ABORT back, so a short feed's
        // DONE never overtakes its own RUNNING.
        int pending = (m->state == MCB_FINISHING && (m->report & MCB_REP_DONE))
                      || (m->state == MCB_ABORTING
                          && (m->report & MCB_REP_ABORT))
                      || (m->report & (MCB_REP_RUNNING | MCB_REP_ARMED));
        // The restore is tried on every tick, also after
        // the bound; the bound only ends the wait while the stepper is
        // busy.  stepper_set_last_step_time refuses while the stepper has
        // moves, so an attempt after the bound succeeds only on an idle
        // stepper.  Without the lead-in step the feed never moved the
        // stepper's clock, so it is not restored (same guard as
        // mcb_stop_feed); the wait for an idle stepper stays.
        // Computed unconditionally.  It used to read
        // "!pending && (...)", which meant that on every tick with a report
        // still queued neither the clock restore nor the idleness test was
        // attempted at all - the opposite of what the comment above says.
        // stepper_set_last_step_time refuses while the stepper still has
        // moves, so an attempt made on such a tick either succeeds on an
        // idle stepper or changes nothing.  Report order is untouched:
        // 'pending' below still holds the finish back with no bound, because
        // a DONE or ABORT must leave before the next ARMED (see the comment
        // at mcb_auto_start and mcb_preempt_stepper).
        int busy = m->primed
                   ? stepper_set_last_step_time(m->stepper_oid
                                                , m->saved_step_clk)
                   : !stepper_is_idle(m->stepper_oid);
        if (pending || (busy && !late)) {
            // previous report still pending, or the last steps still run
            m->time.waketime = t_now + MCB_FINISH_TICKS;
            return SF_RESCHEDULE;
        }
        if (busy) {
            // The bound passed with steps
            // still queued.  Host stepper commands preempt the feed,
            // so they are the feed's own: they are dropped (position
            // corrected by stepper_abort_queue, the dropped steps taken out
            // of the DONE count) and the clock is restored
            // before the stepper is given back and de-energised.  Without
            // the lead-in step the feed queued nothing, so nothing is
            // dropped; the clock is left as it is, and the driver is still
            // de-energised, so the motor is never left
            // powered without an owner.  Counted as FINISH either way.
            mcb_error(m, MCB_E_FINISH);
            if (m->primed) {
                mcb_drop_queue(m);
                stepper_set_last_step_time(m->stepper_oid, m->saved_step_clk);
            }
        }
        stepper_set_next_dir(m->stepper_oid, m->saved_dir);
        mcb_own_stepper(m, 0);
        mcb_deenergise(m);                // FW-2: not under another feed
        if (m->state == MCB_ABORTING) {
            m->report_now = t_now;
            mcb_report(m, MCB_REP_ABORT);
            m->state = MCB_IDLE;
            return SF_DONE;
        }
        mcb_done(m);
        if (m->feed_flags & MCB_F_ABORT) {
            m->state = MCB_IDLE;
            return SF_DONE;
        }
        m->state = MCB_ARMED;
        rest = m->rest_ticks;
        break;
    }
    }
    if (!rest)
        rest = MCB_DEFAULT_REST;
    m->time.waketime += rest;
    return SF_RESCHEDULE;
}

// The timer callback: mcb_event_body bracketed by two cycle-counter reads
// (timer_read_time is DWT->CYCCNT), so the longest run is reported as
// box_faults.mcb_cyc_max (A).  Timer context.
static uint_fast8_t
mcb_event(struct timer *t)
{
    struct mcb_auto *m = container_of(t, struct mcb_auto, time);
    uint32_t start = timer_read_time();
    uint_fast8_t ret = mcb_event_body(m);
    uint32_t cyc = timer_read_time() - start;
    if (cyc > box_faults.mcb_cyc_max)
        box_faults.mcb_cyc_max = cyc;
    return ret;
}
#else
#line 356
static uint_fast8_t
mcb_event(struct timer *t)
{
    struct mcb_auto *m = container_of(t, struct mcb_auto, time);
    uint32_t rest = m->rest_ticks, ms, now;
    uint8_t limit;
    int limit_stable;

    // How much time this tick represents, in milliseconds.  Below one
    // millisecond of rest_ticks the code does not scale at all and charges a
    // flat 5ms, which makes the debounce below far too short for fast polling
    // rates.  (The image computes rest/84000 with a reciprocal multiply by
    // 0x31eea409 >> 46.)
    if (rest >= MCB_TICKS_PER_MS)
        ms = rest / MCB_TICKS_PER_MS;
    else
        ms = 5;

    // Debounce limit A.  m->limit_a is whatever the host last pushed in with
    // set_limit_a; it is not sampled from a pin here.
    limit = m->limit_a;
    if (m->last_limit_a == limit) {
        m->limit_ms += ms;
    } else {
        m->limit_ms = 0;
        m->last_limit_a = limit;
    }
    // Written as two statements, not as "limit && m->limit_ms >= 10": the
    // image reloads limit_ms after both branches above ("ldr r3, [r4, #44]"
    // at 0x0800b74c, reached from the store at 0x0800b744 and from the add
    // at 0x0800b846) and computes the flag as a 0/1 value ("ite ls; movls;
    // movhi" at 0x0800b750); the && form makes gcc thread the cleared-counter
    // path past the test instead.
    limit_stable = 0;
    if (limit)
        limit_stable = m->limit_ms >= MCB_DEBOUNCE_MS;

    // Host-silence watchdog: if no message block has been dispatched for 5
    // seconds, give the stepper back to the host exactly as the end of a feed
    // would, drop to idle and stop the timer.  Deliberately not a shutdown().
    // The test is "last + 5s is before now": the image adds the timeout to
    // mcb_host_last_clock and subtracts the clock from that ("add r2, r0;
    // subs r2, r2, r5; cmp r2, #0; bge" at 0x0800b7fa..0x0800b800), so the
    // stepper is released only once the clock is strictly past the deadline.
    if (mcb_host_last_clock
        && timer_is_before(mcb_host_last_clock + MCB_HOST_TIMEOUT
                           , timer_read_time())) {
        uint32_t args[2];
        args[0] = m->stepper_oid;
        args[1] = saved_step_clk;
        command_set_last_step_clk(args);
        args[0] = m->stepper_oid;
        args[1] = saved_dir != 0;
        command_set_next_step_dir(args);
        m->state = MCB_IDLE;
        gpio_out_write(m->enable, m->invert); // de-energise
        return SF_DONE;
    }

    // Fold this tick into the module's 64-bit clock.  m->start_clock and
    // m->sched_ticks are counted against it, so it has to be advanced before
    // the state machine looks at them.
    now = timer_read_time();
    mcb_clock += now - mcb_clock_last;
    mcb_clock_last = now;

    switch (m->state) {
    case MCB_ARMED:
        if (limit_stable) {
            // Limit A has been asserted long enough: start the feed.
            m->queue_done = 0;
            m->steps = 0;
            m->unused_65 = 0;
            // Re-sample, so start_clock excludes the work done above.
            mcb_clock_last = timer_read_time();
            mcb_clock += mcb_clock_last - now;
            m->sched_ticks = 0;
            m->start_clock = mcb_clock;
            gpio_out_write(m->enable, !m->invert); // energise
            mcb_reset_queue(m);
            mcb_feed_queue(m);
            m->state = MCB_RUNNING;
            sendf("MCB_STATE oid=%c state=%c", m->oid, MCB_RUNNING);
            rest = m->rest_ticks;
        }
        break;
    case MCB_RUNNING:
        // Done when every chunk has been handed over *and* as much real time
        // as the profile covers has gone by.  The m->v test means a profile
        // built with v==0 can never finish this way - but mcb_auto_start()
        // refuses v==0, so in practice v is always non-zero here.
        if (m->v && mcb_clock - m->start_clock >= m->sched_ticks
            && m->queue_done) {
            m->state = MCB_FINISHING;
            // Let the stepper drain the last queued steps before reporting.
            m->time.waketime = timer_read_time() + MCB_FINISH_TICKS;
            return SF_RESCHEDULE;
        }
        // m->steps == 0 means nothing of this feed has been queued yet, so
        // rewind before (re)filling - this is what makes the module replay the
        // same profile on every limit-switch event.
        if (!m->steps)
            mcb_reset_queue(m);
        mcb_feed_queue(m);
        rest = m->rest_ticks;
        break;
    case MCB_FINISHING: {
        // Put the stepper back the way the host left it, de-energise, report,
        // and rearm for the next limit-switch event.
        uint32_t args[2];
        args[0] = m->stepper_oid;
        args[1] = saved_step_clk;
        command_set_last_step_clk(args);
        args[0] = m->stepper_oid;
        args[1] = saved_dir != 0;
        command_set_next_step_dir(args);
        gpio_out_write(m->enable, m->invert);
        m->state = MCB_ARMED;
        sendf("MCB_DONE oid=%c steps=%u limit_state=%c"
              , m->oid, m->steps, m->limit_a);
        rest = m->rest_ticks;
        break;
    }
    case MCB_ABORTING: {
        // Same restore as MCB_FINISHING, but go idle and stop the timer.
        uint32_t args[2];
        args[0] = m->stepper_oid;
        args[1] = saved_step_clk;
        command_set_last_step_clk(args);
        args[0] = m->stepper_oid;
        args[1] = saved_dir != 0;
        command_set_next_step_dir(args);
        gpio_out_write(m->enable, m->invert);
        sendf("MCB_ABORT oid=%c now=%u", m->oid, timer_read_time());
        m->state = MCB_IDLE;
        return SF_DONE;
    }
    }
    // MCB_IDLE and MCB_ERROR fall through to here with nothing done, and the
    // timer is rescheduled anyway - once started it only ever stops through
    // the abort path, the watchdog, or sched_del_timer() from a command.
    if (!rest)
        rest = MCB_DEFAULT_REST;
    m->time.waketime += rest;
    return SF_RESCHEDULE;
}
#endif
#line 502


/****************************************************************
 * Configuration commands
 ****************************************************************/

// Recovered from command_mcb_config @0x08009d94.
void
command_mcb_config(uint32_t *args)
{
    struct mcb_auto *m = oid_alloc(args[0], command_mcb_config, sizeof(*m));
    m->oid = args[0];
    m->state = MCB_IDLE;
    // Clears last_limit_a (0x28) as a halfword, i.e. 0x28 and 0x29 together.
    m->last_limit_a = 0;
    m->pad_29[0] = 0;
    m->unused_65 = 0;
    m->limit_ms = 0;
#if CONFIG_QIDI_BOX_FIXES
    // 0x30 holds the feed pool, set below.
#else
#line 520
    m->unused_30 = 0;
#endif
#line 521
    m->steps = 0;
#if CONFIG_QIDI_BOX_FIXES
    // The feed's own move pool, MCB_RESERVED_SLOTS entries that
    // move_finalize allocates apart from the host pool.  Refused after
    // finalize (shutdown "Move reserve after finalize").
    m->pool = move_pool_reserve(MCB_RESERVED_SLOTS);
#endif
#line 522
    // Note what is *not* initialised: rest_ticks stays 0 (stock: the timer
    // cannot be armed until mcb_query has run; fixed build: mcb_auto_start
    // arms with MCB_DEFAULT_REST), the chunk array and its indices stay
    // 0 from alloc_chunk()'s memset, and m->enable is a null gpio_out until
    // mcb_auto_start supplies the pin.
#line 526
}
DECL_COMMAND(command_mcb_config, "mcb_config oid=%c");

// Recovered from command_mcb_config_stepper @0x08009b28.
// Bind the MCB oid to the stepper oid it drives, and reset the per-feed
// counters.  Replies with the whole binding so the host can confirm it.
void
command_mcb_config_stepper(uint32_t *args)
{
    struct mcb_auto *m = oid_lookup(args[0], command_mcb_config);
#if CONFIG_QIDI_BOX_FIXES
    // Defect E10 (command_mcb_config_stepper, image 0x08009b28): stock sets
    // IDLE under a running feed, leaving its steps queued, the clock
    // unrestored and the motor about to be de-energised under them.  Fixed:
    // the timer is taken out first, and a running feed is ended cleanly
    // (counted as feed_preempt; no DONE, as stock).  The
    // end is reported as MCB_ERROR PREEMPT, as in mcb_preempt_stepper, so
    // no feed ends silently.  State reports still pending (RUNNING, ARMED,
    // STATE4, IDLE) are superseded by the state this command replies with;
    // DONE, ABORT and error codes stay pending.  Task context; the timer is
    // out of the list, so nothing else writes report.
    sched_del_timer(&m->time);
    // FW-26: a re-bind keeps the host's hold
    // on the enable pin, which the shared code below clears.  Read after the
    // timer is out, since a feed start in it clears the flag.
    uint8_t held = m->pad_29[0];
    if (m->state == MCB_RUNNING || m->state == MCB_FINISHING
        || m->state == MCB_ABORTING) {
        box_faults.feed_preempt++;
        mcb_error(m, MCB_E_PREEMPT);
        mcb_stop_feed(m, 1);
    }
    m->report &= ~(MCB_REP_RUNNING | MCB_REP_ARMED | MCB_REP_STATE4
                   | MCB_REP_IDLE);
#endif
#line 536
    m->oid = args[0];
    m->stepper_oid = args[1];
    m->limit_ms = 0;
#if CONFIG_QIDI_BOX_FIXES
    // 0x30 holds the feed pool from mcb_config; it is kept.
#else
#line 539
    m->unused_30 = 0;
#endif
#line 540
    m->steps = 0;
    m->state = MCB_IDLE;
    m->last_limit_a = 0;
    m->pad_29[0] = 0;
#if CONFIG_QIDI_BOX_FIXES
    m->pad_29[0] = held;        // FW-26, see above
#endif
#line 544
    m->unused_65 = 0;
    // polarity and pullup are read here ("ldrb.w r4, [r4, #36]" at
    // 0x08009b68, "ldrb.w r0, [r4, #37]" at 0x08009b4e) but no function of
    // this module stores to offset 0x24 or 0x25, and the image's only byte
    // stores to those offsets (0x0800bf3a, 0x0800bf56, 0x0800bf86) are in
    // command_endstop_home, on an endstop oid.  So they hold the zero left by
    // alloc_chunk().  The image does not show what was meant to set them.
    // The reply reads the fields just written back from m, not args: the
    // image passes the registers that were stored (r1 from "strb r1, [r4,
    // #16]" at 0x08009b4a, r2 from "strb r2, [r4, #17]" at 0x08009b52, with
    // "uxtb r2, r2" at 0x08009b70) and the zero stored to the state, instead
    // of reloading args after the byte stores.
    sendf("MCB_CONFIG_STEPPER oid=%c stepper_oid=%c state=%c polarity=%c"
          " pullup=%c"
          , m->oid, m->stepper_oid, m->state, m->polarity, m->pullup);
}
DECL_COMMAND(command_mcb_config_stepper
             , "mcb_config_stepper oid=%c stepper_oid=%c");

// Recovered from command_mcb_query @0x08009dc0.
// Set the timer period for this oid and report the current state.  In stock
// this is the only way to give the module a rest_ticks; the fixed build falls
// back to MCB_DEFAULT_REST.
#if CONFIG_QIDI_BOX_FIXES
// Defect E1 (DEFECTS.md E; mcb_query, image
// 0x08009dc0..0x08009e36): stock deletes the timer and never re-adds it,
// so a query during a feed stops the feed mid-way with no DONE.  Fixed:
// IDLE and ERROR behave as stock (timer deleted, waketime and period set,
// not re-added); ARMED updates only rest_ticks, which the scheduled timer
// uses from its next tick; RUNNING, FINISHING and ABORTING leave timer and
// period alone.  The reply keeps the stock format and reports the
// rest_ticks in force.  Task context.
void
command_mcb_query(uint32_t *args)
{
    struct mcb_auto *m = oid_lookup(args[0], command_mcb_config);
    // FW-8: clamped before the multiply, which therefore cannot wrap; the
    // reply reports the period in force.
    uint32_t rest = !args[2] ? MCB_DEFAULT_REST
        : args[2] > MCB_MAX_REST / MCB_TICKS_PER_US ? MCB_MAX_REST
        : args[2] * MCB_TICKS_PER_US;
    // FW-34: the timer could move ARMED to
    // RUNNING between the state read and the store of the period.  Both are
    // now one interrupts-off section (sched_del_timer nests inside it).
    irqstatus_t flag = irq_save();
    uint8_t s = m->state;
    if (s == MCB_IDLE || s == MCB_ERROR) {
        sched_del_timer(&m->time);        // stock: the timer is not re-added
        m->time.waketime = args[1] + timer_read_time();
        m->time.func = mcb_event;
        m->rest_ticks = rest;
    } else if (s == MCB_ARMED) {
        m->rest_ticks = rest;             // the scheduled timer uses it next tick
    }
    irq_restore(flag);
    // RUNNING, FINISHING, ABORTING: timer and period stay as they are
    rest = m->rest_ticks;
    sendf("MCB_QUERY oid=%c state=%c rest_ticks=%u steps_cycle=%u"
          , m->oid, m->state, rest ? rest / MCB_TICKS_PER_MS : 0, m->steps);
}
#else
#line 567
void
command_mcb_query(uint32_t *args)
{
    struct mcb_auto *m = oid_lookup(args[0], command_mcb_config);
    uint32_t rest;

    // Take the timer out of the schedule so the fields below can be written
    // without racing the scheduler.  Note that it is never put back: only
    // mcb_auto_start() calls sched_add_timer().
    sched_del_timer(&m->time);
    // The "clock" argument is treated as a delay from now, not as an absolute
    // clock the way every stock Klipper command uses that name.
    m->time.waketime = args[1] + timer_read_time();
    m->time.func = mcb_event;
    // args[2] is read only now, after the two timer stores: "ldr r3, [r5,
    // #8]" at 0x08009df6 sits between "str r3, [r4, #8]" (0x08009df4) and
    // "str r2, [r4, #4]" (0x08009df8).
    if (args[2])
        // The argument is microseconds, not ticks - again contrary to the
        // name in the command format string.
        rest = args[2] * MCB_TICKS_PER_US;
    else
        rest = MCB_DEFAULT_REST;
    m->rest_ticks = rest;
    // The response's "rest_ticks" carries milliseconds and its "steps_cycle"
    // carries the step counter of the current feed.  The millisecond value is
    // computed from the local 'rest' with a zero test, after the two branches
    // have joined: the image keeps that test on the non-zero path ("cmp r3,
    // #0; beq" at 0x08009e24, after "mul.w r3, r2, r3" at 0x08009e18) and
    // folds it to the constant 5 on the default path ("movs r3, #5" at
    // 0x08009e06), with the oid and state loads and the rest_ticks store
    // copied into both paths ahead of the shared sendf tail at 0x08009e08.
    // A product of exactly 0 (args[2] a multiple of 2^30) reports 0.
    sendf("MCB_QUERY oid=%c state=%c rest_ticks=%u steps_cycle=%u"
          , m->oid, m->state, rest ? rest / MCB_TICKS_PER_MS : 0
          , m->steps);
    // args[3] (retransmit_count) and args[4] (invert) are parsed off the wire
    // and never read: no instruction in 0x08009dc0..0x08009e36 loads [r5,
    // #12] or [r5, #16].
}
#endif
#line 607
DECL_COMMAND(command_mcb_query, "mcb_query oid=%c clock=%u rest_ticks=%u"
             " retransmit_count=%c invert=%c");


/****************************************************************
 * Profile generation
 ****************************************************************/

#define MCB_ABS(v) ((v) < 0 ? -(v) : (v))

// Recovered from the inlined ramp fitting at 0x0800a0e0..0x0800a14a (the
// acceleration copy) and 0x0800a330..0x0800a3b8 (the deceleration copy); both
// are the same code.
//
// Pick the per-step 'add' term that walks the step interval from 'interval' to
// 'next_interval' over '*pcount' steps.
//
// Fixed build: 'add' is delta/n truncated;
// the next chunk starts from the target rate given by v^2 = v0^2 +/- 2*a*s
// over the steps emitted so far, so a truncated add or dv never stops the
// ramp. The jump at a chunk boundary is at most min(|delta|, n - 1) ticks of
// interval, i.e. never more than that chunk's own planned change.  *pcount
// is not changed.
//
// Stock: two corrections are applied:
//  - if the whole chunk would not change the interval by at least
//    interval/64, the step count is halved until it does, because 'add' is an
//    integer and would otherwise truncate to zero; stock halves the count,
//    which can collapse a chunk to one step and stall the ramp;
//  - 'add' is clamped so that interval + add*(count-1), the interval the
//    chunk ends on, stays inside [MCB_MIN_INTERVAL, MCB_MAX_INTERVAL]
//    (the fixed build keeps this clamp).
// Returns that end interval; *pcount and *padd receive the fitted values.
//
// Image evidence for the form below: the n==0 division is skipped and the
// count==1 exit clamps 'add' and leaves without the range correction
// (0x0800a118, 0x0800a122..0x0800a138); the end interval is computed with
// mlalt from the untruncated 64-bit 'fix' (0x0800a1c2, 0x0800a1f6).
#line 634
static inline uint32_t
mcb_fit_ramp(uint32_t interval, uint32_t next_interval
             , uint16_t *pcount, int16_t *padd)
{
#if CONFIG_QIDI_BOX_FIXES
    // Defect E4 (DEFECTS.md E, 0x0800a070 / 0x0800a2e4): a
    // chunk of one step has no interval change to fit (n would be 0).
    if (*pcount < 2) {
        *padd = 0;
        return interval;
    }
    // No halving loop.  'add' lies between 0 and
    // delta/n, so the end interval lies between the start and the target,
    // both inside [MCB_MIN_INTERVAL, MCB_MAX_INTERVAL]; the int16 clamp can
    // bind only above 229000 ticks (below 367 steps/s).  The range
    // correction is kept as in stock.
    int32_t n = (int32_t)*pcount - 1, add;
    int32_t delta = next_interval - interval;
    add = delta / n;
    if (add < -32768)
        add = -32768;
    else if (add > 32767)
        add = 32767;
    if ((int64_t)add * n + interval < MCB_MIN_INTERVAL) {
        int64_t fix = ((int64_t)MCB_MIN_INTERVAL - interval) / n;
        if (add < fix)
            add = fix;
    } else if ((int64_t)add * n + interval > MCB_MAX_INTERVAL) {
        int64_t fix = ((int64_t)MCB_MAX_INTERVAL - interval) / n;
        if (fix < add)
            add = fix;
    }
    *padd = add;
    return add * n + interval;
#else
#line 638
    // count is a uint16_t local: the image halves it with "adds r4, #1;
    // ubfx r3, r4, #1, #15" (0x0800a112, 0x0800a382), keeping the 16-bit
    // mask, and stores it back without a "uxth" (0x0800a1c8, 0x0800a3fa).
    // A uint32_t count builds "lsrs" there and an extra "uxth" at every exit.
    uint16_t count = *pcount;
    uint32_t min_delta = interval >> 6;
    int32_t n = (int32_t)count - 1, add;
    int32_t delta = next_interval - interval;
    uint32_t end;

    if (!min_delta)
        min_delta = 1;
    add = delta / n;
    while (n * MCB_ABS(add) < (int32_t)min_delta) {
        count = ((count + 1) & 0xffff) >> 1;
        n = (int32_t)count - 1;
        add = n ? delta / n : 0;
        if (count == 1) {
            if (add < -32768)
                add = -32768;
            else if (add > 32767)
                add = 32767;
            goto done;
        }
    }
    if (add < -32768)
        add = -32768;
    else if (add > 32767)
        add = 32767;
    if ((int64_t)add * n + interval < MCB_MIN_INTERVAL) {
        // 'add' is too negative - raise it just enough.
        int64_t fix = ((int64_t)MCB_MIN_INTERVAL - interval) / n;
        if (add < fix)
            add = fix;
    } else if ((int64_t)add * n + interval > MCB_MAX_INTERVAL) {
        // 'add' is too positive - lower it just enough.
        int64_t fix = ((int64_t)MCB_MAX_INTERVAL - interval) / n;
        if (fix < add)
            add = fix;
    }
done:
    end = add * n + interval;
    *pcount = count;
    *padd = add;
    return end;
#endif
#line 683
}


// Recovered from the chunk prologue at 0x0800a084..0x0800a028 and
// 0x0800a2f8..0x0800a2b0.  How many steps the next chunk should carry: no more
// than are left, no more than one queue_step can express, and no more than
// about 40ms worth at the current rate - but never fewer than
// MCB_MIN_CHUNK_STEPS even when fewer than that are left.  Stock only: that
// floor is where the remaining-step underflow described in
// command_mcb_auto_start() comes from.  The fixed build caps want at the
// steps remaining (mcb_chunk_steps), so the subtraction cannot wrap.
//
#line 692
static uint16_t
mcb_chunk_steps(uint32_t remaining, uint32_t rate)
{
    // want and by_time are uint16_t: the image clamps remaining to 128 and
    // then zero-extends the result with "uxth r4, r4" (0x0800a09e,
    // 0x0800a314), between the interval division and its clamp.  With
    // uint32_t locals and explicit casts that "uxth" is folded away.
    uint16_t want = remaining > MCB_MAX_CHUNK_STEPS
                    ? MCB_MAX_CHUNK_STEPS : remaining;
    uint16_t by_time;

    if (!rate) {
        by_time = MCB_MIN_CHUNK_STEPS;
    } else {
        by_time = (uint64_t)rate * MCB_CHUNK_TICKS / MCB_CLOCK_FREQ;
        if (by_time < MCB_MIN_CHUNK_STEPS)
            by_time = MCB_MIN_CHUNK_STEPS;
        else if (by_time > MCB_MAX_CHUNK_STEPS)
            by_time = MCB_MAX_CHUNK_STEPS;
    }
    if (by_time < want)
        want = by_time;
    if (want < MCB_MIN_CHUNK_STEPS)
        want = MCB_MIN_CHUNK_STEPS;
#if CONFIG_QIDI_BOX_FIXES
    // Defect E4 (DEFECTS.md E; the 8-step floor makes
    // "accel -= count" at 0x0800a070 and "decel -= count" at 0x0800a2e4
    // wrap when 1..7 steps are left, and the profile then burns all 1024
    // chunks).  Fixed: never more steps than remain.
    if (want > remaining)
        want = remaining;
#endif
#line 716
    return want;
}

// Recovered from the step interval helper repeated at 0x0800a08e and
// 0x0800a2f0: ticks per step at 'rate' steps per second, clamped.
static uint32_t
mcb_rate_to_interval(uint32_t rate)
{
    uint32_t interval = MCB_CLOCK_FREQ / (rate ? rate : 1);
    if (interval > MCB_MAX_INTERVAL)
        interval = MCB_MAX_INTERVAL;
    return interval;
}

// Recovered from the end-of-chunk clamp at 0x0800a034..0x0800a05a and
// 0x0800a2bc..0x0800a2d8: the rate the next chunk starts from.
static uint32_t
mcb_interval_to_rate(uint32_t interval)
{
    // The lower bound is written first: the image applies the upper bound
    // first ("it cs; movcs" at 0x0800a038, 0x0800a2be) and the lower one
    // after it ("it cc; movcc" at 0x0800a04e, 0x0800a2d0), and gcc 10.3
    // emits these two clamps in the reverse of their source order.
    if (interval < MCB_MIN_INTERVAL)
        interval = MCB_MIN_INTERVAL;
    if (interval > MCB_MAX_INTERVAL - 1)
        interval = MCB_MAX_INTERVAL;
    return MCB_CLOCK_FREQ / interval;
}
#if CONFIG_QIDI_BOX_FIXES

// Integer square root of a 64-bit value (floor),
// for the ramp targets below.  At most 32 passes; the result is below 2^32.
static uint32_t
mcb_isqrt64(uint64_t x)
{
    uint64_t r = 0, bit = (uint64_t)1 << 62;
    while (bit > x)
        bit >>= 2;
    while (bit) {
        if (x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return r;
}

// Rate after 'steps' steps of constant
// acceleration from a rate whose square is base_sq: v^2 = v0^2 + 2*a*s
// (decel: minus).  0 when a deceleration would pass standstill; capped at
// cap (saturating, no wrap).  a_abs <= INT32_MAX (mcb_auto_start keeps a
// above INT32_MIN), so 2 * a_abs < 2^32 and the product with a 32-bit
// step count is below 2^64.  The target depends only on the steps emitted,
// so truncation in one chunk cannot accumulate into the next.
static uint32_t
mcb_ramp_rate(uint64_t base_sq, uint32_t a_abs, uint32_t steps, int decel
              , uint32_t cap)
{
    uint64_t inc = (uint64_t)a_abs * 2 * steps;
    uint64_t sq;
    if (decel)
        sq = inc < base_sq ? base_sq - inc : 0;
    else if (inc > UINT64_MAX - base_sq)
        return cap;
    else
        sq = base_sq + inc;
    uint32_t r = mcb_isqrt64(sq);
    return r > cap ? cap : r;
}
#endif
#line 745


/****************************************************************
 * mcb_auto_start
 ****************************************************************/

// Recovered from command_mcb_auto_start @0x08009e58 (1546 bytes, the largest
// function in the image).
//
// Expand a trapezoidal profile - accelerate from MCB_START_RATE to v, cruise,
// decelerate - into m->chunks, then arm the timer so that the next stable
// limit-A assertion plays it.  Nothing moves yet; the reply is an MCB_STATE
// carrying MCB_ARMED.
//
// Distances come straight from v^2 = v0^2 + 2*a*s:
//   accel steps = (v^2 - MCB_START_RATE^2) / (2*|a|)
//   decel steps = v^2 / (2*|a|)
// If those two together exceed lmax there is no room to reach v, and the code
// does not solve for the peak rate: it ramps up for half of lmax and down for
// the rest.  Stock also clears its local copy of v (m->v keeps the host's
// value), so that ramp runs free; the fixed build keeps v
// as the cap (FW-23).
void
command_mcb_auto_start(uint32_t *args)
{
    struct mcb_auto *m = oid_lookup(args[0], command_mcb_config);
    uint32_t v, lmax, rate, accel, decel, cruise, a_abs;
    int32_t a;
    uint64_t s_accel, s_decel;
    // uint16_t: the image truncates the index after every increment,
    // "add.w r9, r9, #1; uxth.w r9, r9" at 0x0800a03c..0x0800a042.
    uint16_t idx;

    // Stop the timer before rewriting the profile it reads.
    sched_del_timer(&m->time);
#if CONFIG_QIDI_BOX_FIXES
    // Defect E10 (command_mcb_auto_start, image 0x08009e58): a start during
    // a running feed re-ran gpio_out_setup with the disabled level under
    // the queued steps.  Fixed: the running feed is ended cleanly first
    // (feed_preempt, no DONE, as stock), then the new profile is built.
    // The error codes of the previous session may be sent again.
    if (m->state == MCB_RUNNING || m->state == MCB_FINISHING
        || m->state == MCB_ABORTING) {
        box_faults.feed_preempt++;
        mcb_stop_feed(m, 1);
    }
    m->err_sent = 0;
    // An MCB_F_WAIT (or any other feed flag) left from an
    // earlier session is cleared, so the BUSY wait of the new session
    // starts from its own first busy tick, not from an old wait_start.
    m->feed_flags = 0;
    // State reports of the previous session are
    // superseded by the MCB_STATE this command sends; DONE, ABORT and error
    // codes stay pending.  The timer is out of the list (deleted above) and
    // the report task is a task, so nothing writes report concurrently.
    // An unsent ARMED of an earlier start is superseded
    // too.
    m->report &= ~(MCB_REP_RUNNING | MCB_REP_STATE4 | MCB_REP_IDLE
                   | MCB_REP_ARMED);
#endif
#line 780

    m->v = args[1];
    m->a = args[2];
    m->lmax = args[3];
    m->dir = args[4];
    m->steps = 0;
    m->state = MCB_ARMED;
    m->unused_65 = 0;
    m->invert = args[6];
    // The pin is (re)claimed on every mcb_auto_start, and the initial level is
    // the inverted sense, i.e. the motor starts disabled.  Reclaiming a pin
    // that is already set up is harmless on stm32 but means the enable pin can
    // silently move between calls.
    //
    // In the original image the byte is loaded and stored to m->invert raw at
    // 0x08009ea8 (a plain byte, not a bitfield or a bool), then compared
    // against zero at 0x08009eb4, and the call is made from one of two sites:
    // 0x08009eba with the value 0, 0x08009f2a with the value 1.  OPEN: this
    // single call builds one call site ("subs; it ne; movne r2, #1"); written
    // as two calls in an if/else the build reproduces 0x08009e58..0x08009f3a
    // except one spill slot, but the rest of the function then agrees in
    // fewer instructions (157 of 588 against 179), so the single call stays
    // until the whole function can be matched (tools/compare_code.py).
#if CONFIG_QIDI_BOX_FIXES
    // FW-2: if another object's running
    // feed uses this pin, the setup writes that feed's active level, not
    // this object's disabled level.  gpio_out_reset writes the level before
    // it sets the output mode, so writing the active level again does not
    // glitch the pin.  The test and the setup are one interrupts-off
    // section.  The pin number is kept for mcb_enable_user().
    // FW-26: after a preempt the host drives
    // this pin, and setting it up again wrote the disabled level under the
    // host's move.  Nothing is written then, so a driver the host has
    // switched off since is not energised either.
    {
        irqstatus_t flag = irq_save();
        if (!(m->pad_29[0] && m->enable.regs && m->enable_pin == args[5])) {
            struct mcb_auto *o = mcb_enable_user(m, args[5]);
            m->enable = gpio_out_setup(args[5]
                                       , o ? !o->invert : m->invert != 0);
            m->enable_pin = args[5];
            m->pad_29[0] = 0;
        }
        irq_restore(flag);
    }
    // Defect E3 and A (DEFECTS.md E): an a == INT32_MIN overflows
    // a_abs * 2, and a v above one step edge per 175 ticks cannot be
    // stepped.  Fixed: v is lowered to the shortest step interval, reported
    // as RATE; a is kept one above INT32_MIN.  F6 (2026-12-07): stock
    // accepts any v and its one-chunk-per-tick supply sets the real rate;
    // F5 also lowered v to what MCB_PUSH_MAX chunks per period could
    // supply, which no longer applies (MCB_PUSH_MAX is 1, as stock).  rest
    // is the period the timer will run with.
    uint32_t rest = m->rest_ticks ? m->rest_ticks : MCB_DEFAULT_REST;
    if (m->v > MCB_EDGE_MAX_RATE) {
        m->v = MCB_EDGE_MAX_RATE;
        mcb_error(m, MCB_E_RATE);
    }
    if ((int32_t)m->a == INT32_MIN)
        m->a = (uint32_t)(INT32_MIN + 1); // a_abs * 2 fits in 32 bits
#else
#line 803
    m->enable = gpio_out_setup(args[5], m->invert != 0);
#endif
#line 804

    a = m->a;
    v = m->v;
    lmax = m->lmax;
    a_abs = MCB_ABS(a);
    // Clears chunk_count and chunk_read together as one 32-bit store.  Note
    // that primed/skip_steps at 0x206c/0x206e are *not* cleared here; only
    // mcb_reset_queue() does that.
    m->chunk_count = 0;
    m->chunk_read = 0;

    // The ramp always starts from a standing jump to min(v, 1000) steps/s.
    rate = v > MCB_START_RATE ? MCB_START_RATE : v;

    // A zero step budget or a zero rate leaves the oid in MCB_ERROR and sends
    // the host nothing at all - no MCB_ERR and no MCB_STATE: the branches at
    // 0x08009efc and 0x08009f02 jump past the MCB_ERR call at 0x08009faa
    // straight to the state store at 0x08009fae.
    // rate and |a| are computed ahead of these two tests in the image
    // (0x08009ed8..0x08009ef8), and the rate==0 guards inside the loops at
    // 0x08009f56, 0x0800a08c and 0x0800a304 survive.  Written without a
    // branch-expect hint the compiler sinks rate below the tests and removes
    // those guards.  The image does not show how QIDI spelled the test.
    if (unlikely(!lmax || !v))
        goto fail;

    s_accel = s_decel = 0;
    if (a) {
        if (v <= rate) {
            s_decel = (uint64_t)v * v / (a_abs * 2);
        } else {
            uint64_t vv = (uint64_t)v * v;
            s_accel = (vv - (uint64_t)rate * rate) / (a_abs * 2);
            s_decel = vv / (a_abs * 2);
            if (s_accel >= lmax)
                s_accel = lmax;
        }
        if (s_decel >= lmax)
            s_decel = lmax;
    }
    if (s_accel + s_decel <= lmax) {
        accel = s_accel;
        decel = s_decel;
        cruise = lmax - accel - decel;
    } else {
        // Not enough room for a full trapezoid; see the function comment.
        // Stock clears the local v here, never m->v (one store, 0x08009e8c).
        // Fixed build (FW-23): v is kept and caps the ramp.
        accel = lmax >> 1;
        decel = lmax - (lmax >> 1);
        cruise = 0;
#if !CONFIG_QIDI_BOX_FIXES
#line 855
        v = 0;
#endif
#line 856
    }

    // --- acceleration ramp ---------------------------------------------
    // Builds chunks from index 0 up.  Each pass works out the interval for
    // the current rate, how many steps the chunk should hold, the rate the
    // chunk should end at (rate + a*dt), and fits an 'add' to get there.
#if CONFIG_QIDI_BOX_FIXES
    // Each chunk ends at the
    // target rate of v^2 = v0^2 + 2*a*s over all steps emitted so far
    // (mcb_ramp_rate), counted from the standing-jump rate, and the next
    // chunk starts from that target, not from the truncated end interval;
    // with a == 0 (the host default) nothing changes.
    {
        uint64_t base_sq = (uint64_t)rate * rate;
        uint32_t done = 0;
        idx = 0;
        while (accel) {
            struct mcb_chunk *c = &m->chunks[idx];
            uint32_t interval = mcb_rate_to_interval(rate), end;
            uint32_t next_interval = 0;
            uint16_t count = mcb_chunk_steps(accel, rate);
            int16_t add;

            if (!a) {
                add = 0;
                end = interval;
            } else {
                done += count;
                uint32_t next_rate = mcb_ramp_rate(base_sq, a_abs, done, 0
                                                   , v ? v : UINT32_MAX);
                if (!next_rate)
                    next_rate = 1;
                next_interval = MCB_CLOCK_FREQ / next_rate;
                if (next_interval > MCB_MAX_INTERVAL)
                    next_interval = MCB_MAX_INTERVAL;
                if (next_interval < MCB_MIN_INTERVAL)
                    next_interval = MCB_MIN_INTERVAL;
                end = mcb_fit_ramp(interval, next_interval, &count, &add);
            }

            idx++;
            m->chunk_count = idx;
            c->add = add;
            c->interval = interval;
            c->count = count;
            rate = mcb_interval_to_rate(a ? next_interval : end);
            // Never exceed the requested cruise rate.  That includes the
            // "no room for a trapezoid" path, where stock has v == 0 and no
            // cap (FW-23).
            if (v && v <= rate)
                rate = v;
            // count <= accel: mcb_chunk_steps caps it at the steps left
            // (defect E4 fix), so this cannot wrap.
            accel -= count;
            if (!accel)
                break;
            if (idx >= MCB_MAX_CHUNKS)
                goto overflow;
        }
    }
#else
#line 862
    idx = 0;
    while (accel) {
        struct mcb_chunk *c = &m->chunks[idx];
        uint32_t interval = mcb_rate_to_interval(rate), end;
        uint16_t count = mcb_chunk_steps(accel, rate);
        int16_t add;

        if (!a) {
            add = 0;
            end = interval;
        } else {
            // Speed gained over this chunk: a * (interval*count/CLOCK_FREQ).
            uint32_t dv = (uint32_t)((uint64_t)interval * MCB_ABS(a) * count
                                     / MCB_CLOCK_FREQ);
            uint32_t next_rate = rate + dv;
            uint32_t next_interval;
            if (!next_rate)
                next_rate = 1;
            next_interval = MCB_CLOCK_FREQ / next_rate;
            if (next_interval > MCB_MAX_INTERVAL)
                next_interval = MCB_MAX_INTERVAL;
            if (next_interval < MCB_MIN_INTERVAL)
                next_interval = MCB_MIN_INTERVAL;
            end = mcb_fit_ramp(interval, next_interval, &count, &add);
        }

        idx++;
        m->chunk_count = idx;
        c->add = add;
        c->interval = interval;
        c->count = count;
        rate = mcb_interval_to_rate(end);
        // Never exceed the requested cruise rate.  Disabled (v == 0) on the
        // "no room for a trapezoid" path, so that ramp runs to wherever the
        // step split takes it.
        if (v && v <= rate)
            rate = v;
        // Stock only: defect, at 0x0800a070: mcb_chunk_steps() has a floor of
        // 8 steps, so when fewer than 8 steps are left this subtraction wraps
        // and the loop keeps building chunks until it hits the array bound
        // below and fails with MCB_ERR.  Reachable for any profile whose
        // accel or decel phase is 1..7 steps long.
        accel -= count;
        if (!accel)
            break;
        if (idx >= MCB_MAX_CHUNKS)
            goto overflow;
    }
#endif
#line 910

    // --- cruise --------------------------------------------------------
    // Flat chunks at v.  No 8-step floor here, so this phase cannot wrap.
    if (cruise) {
        uint32_t interval = 0;
        if (!v)
            v = 1;   // only reachable with a_abs == 0 and v == 0, which the
                     // zero-rate rejection above has already excluded
        while (1) {
            struct mcb_chunk *c;
            uint32_t n;
            if (m->chunk_count >= MCB_MAX_CHUNKS)
                goto overflow;
            c = &m->chunks[m->chunk_count];
            interval = MCB_CLOCK_FREQ / v;
            if (interval < MCB_MIN_INTERVAL)
                interval = MCB_MIN_INTERVAL;
            if (interval > MCB_MAX_INTERVAL)
                interval = MCB_MAX_INTERVAL;
            n = cruise > MCB_MAX_CHUNK_STEPS ? MCB_MAX_CHUNK_STEPS : cruise;
            m->chunk_count++;
            cruise -= n;
            c->add = 0;
            c->interval = interval;
            c->count = n;
            if (!cruise)
                break;
        }
        rate = MCB_CLOCK_FREQ / interval;
    }

    // --- deceleration ramp ---------------------------------------------
    // Same as the acceleration ramp with the sign of dv flipped; if the chunk
    // would take the rate to zero or below, the interval is pinned at
    // MCB_MAX_INTERVAL (10 steps/s) instead, so the profile never really
    // reaches a standstill.
#if CONFIG_QIDI_BOX_FIXES
    // As the acceleration ramp, the target rate of
    // each chunk is v^2 = v0^2 - 2*a*s over the deceleration steps emitted
    // so far, from the rate at the start of the ramp.  A target at or past
    // standstill pins the interval at MCB_MAX_INTERVAL (10 steps/s), as
    // stock does.
    if (decel) {
        uint64_t dbase_sq = (uint64_t)rate * rate;
        uint32_t ddone = 0;
        while (1) {
            struct mcb_chunk *c;
            uint32_t interval, end, next_interval = 0;
            uint16_t count;
            int16_t add;

            if (m->chunk_count >= MCB_MAX_CHUNKS)
                goto overflow;
            c = &m->chunks[m->chunk_count];
            count = decel > MCB_MAX_CHUNK_STEPS
                    ? MCB_MAX_CHUNK_STEPS : decel;
            interval = mcb_rate_to_interval(rate);
            count = mcb_chunk_steps(count, rate);

            if (!a) {
                add = 0;
                end = interval;
            } else {
                ddone += count;
                uint32_t next_rate = mcb_ramp_rate(dbase_sq, a_abs, ddone, 1
                                                   , UINT32_MAX);
                if (next_rate) {
                    next_interval = MCB_CLOCK_FREQ / next_rate;
                    if (next_interval > MCB_MAX_INTERVAL)
                        next_interval = MCB_MAX_INTERVAL;
                    if (next_interval < MCB_MIN_INTERVAL)
                        next_interval = MCB_MIN_INTERVAL;
                } else {
                    next_interval = MCB_MAX_INTERVAL;
                }
                end = mcb_fit_ramp(interval, next_interval, &count, &add);
            }

            m->chunk_count++;
            // At least 10 steps/s (MCB_MAX_INTERVAL), as the stock pin.
            rate = mcb_interval_to_rate(a ? next_interval : end);
            c->interval = interval;
            c->add = add;
            c->count = count;
            // count <= decel (mcb_chunk_steps, defect E4 fix): no wrap.
            decel -= count;
            if (!decel)
                break;
        }
    }
#else
#line 946
    if (decel) {
        while (1) {
            struct mcb_chunk *c;
            uint32_t interval, end;
            uint16_t count;
            int16_t add;

            if (m->chunk_count >= MCB_MAX_CHUNKS)
                goto overflow;
            c = &m->chunks[m->chunk_count];
            count = decel > MCB_MAX_CHUNK_STEPS
                    ? MCB_MAX_CHUNK_STEPS : decel;
            interval = mcb_rate_to_interval(rate);
            count = mcb_chunk_steps(count, rate);

            if (!a) {
                add = 0;
                end = interval;
            } else {
                uint32_t dv = (uint32_t)((uint64_t)interval * MCB_ABS(a) * count
                                         / MCB_CLOCK_FREQ);
                uint32_t next_interval;
                if (dv < rate) {
                    next_interval = MCB_CLOCK_FREQ / (rate - dv);
                    if (next_interval > MCB_MAX_INTERVAL)
                        next_interval = MCB_MAX_INTERVAL;
                    if (next_interval < MCB_MIN_INTERVAL)
                        next_interval = MCB_MIN_INTERVAL;
                } else {
                    next_interval = MCB_MAX_INTERVAL;
                }
                end = mcb_fit_ramp(interval, next_interval, &count, &add);
            }

            m->chunk_count++;
            rate = mcb_interval_to_rate(end);
            c->interval = interval;
            c->add = add;
            c->count = count;
            // Stock only: same 8-step-floor underflow as the acceleration
            // ramp, at 0x0800a2e4.
            decel -= count;
            if (!decel)
                break;
        }
    }
#endif
#line 992

    goto armed;

#if CONFIG_QIDI_BOX_FIXES
    // Defect E2 (DEFECTS.md E; the v == 0 / lmax == 0 branches
    // at 0x08009efa and 0x08009f02 jump past MCB_ERR at 0x08009fa4 and send
    // nothing).  Fixed: every rejection sends MCB_ERR with MCB_ERROR (START
    // or PROFILE) and MCB_STATE 4 through the report task.
fail:       // v == 0 or lmax == 0
    mcb_error(m, MCB_E_START);
    goto rejected;
overflow:
    mcb_error(m, MCB_E_PROFILE);
rejected:
    m->state = MCB_ERROR;
    mcb_report(m, MCB_REP_STATE4);
    return;
#else
#line 995
overflow:
    // The profile needs more than MCB_MAX_CHUNKS chunks.  This is the only
    // error path that tells the host anything.  Image: the MCB_ERR call at
    // 0x08009fa4 falls straight into the state store at 0x08009fae, and the
    // zero-rate / zero-budget rejections above jump to that store past the
    // call, so the three failures share one tail.  The source order -
    // MCB_ERR before the final MCB_STATE - is what the original's response
    // id numbering (MCB_ERR -18, MCB_STATE -19) requires; the image's own
    // block layout is the compiler's and does not show it.
    sendf("MCB_ERR oid=%c", m->oid);
fail:
    m->state = MCB_ERROR;
    return;
#endif
#line 1008

#if CONFIG_QIDI_BOX_FIXES
armed:
    // The stock last_step_clk reply (command context, as stock).
    {
        uint32_t sargs[1] = { m->stepper_oid };
        command_get_last_step_clk(sargs);
    }
    // E: the timer is always armed, with the default period
    // when mcb_query has not set one, and every add sits directly after a
    // delete of the same timer.
    // The MCB_STATE 1 reply is sent by the
    // report task (MCB_REP_ARMED), after any DONE or ABORT of the previous
    // feed still unsent, and before the RUNNING of this session.  It is
    // queued while the timer is still out of the list, so no
    // timer run can interleave with the read-modify-write of report.
    m->time.func = mcb_event;
    m->rest_ticks = rest;
    mcb_report(m, MCB_REP_ARMED);
    m->time.waketime = rest + timer_read_time();
    sched_del_timer(&m->time);            // already out; kept next to the add
    sched_add_timer(&m->time);
#else
#line 1009
armed:
    // Reading the stepper's step clock here has no effect on the profile; it
    // is called for the last_step_clk response it emits, which lets the host
    // line its own step bookkeeping up with ours before the feed starts.
    {
        uint32_t sargs[1] = { m->stepper_oid };
        command_get_last_step_clk(sargs);
    }
    // The timer can only be armed if mcb_query() has already supplied a
    // rest_ticks.  With rest_ticks still zero the oid sits in MCB_ARMED
    // forever and no feed will ever happen.
    if (m->rest_ticks) {
        m->time.waketime = m->rest_ticks + timer_read_time();
        sched_add_timer(&m->time);
    }
    sendf("MCB_STATE oid=%c state=%c", m->oid, m->state);
#endif
#line 1025
}
DECL_COMMAND(command_mcb_auto_start, "mcb_auto_start oid=%c v=%u a=%u lmax=%u"
             " dir=%i enable=%i invert=%i");


/****************************************************************
 * mcb_auto_abort
 ****************************************************************/

// Recovered from command_mcb_auto_abort @0x0800a4c4.
// Cancel a feed.  A running feed cannot just be dropped - the stepper's move
// queue is already full of our steps - so stepper_abort() throws those away
// and the oid goes to MCB_ABORTING, where the timer waits 10ms for the
// stepper to come to rest before it restores the stepper and reports.  An
// armed-but-not-yet-started feed is simply discarded.
#if CONFIG_QIDI_BOX_FIXES
// Defects E8 and E11 (DEFECTS.md E; command_mcb_auto_abort,
// image 0x0800a4c4): stock rewrites the waketime of a timer that is in the
// scheduler's list (E8, breaks its order) and ignores an abort in
// FINISHING (E11).  Fixed: RUNNING drops the queued steps, takes the timer
// out, sets ABORTING with a new waketime and adds it back; FINISHING marks
// the feed so that the pending DONE is still sent and the object then goes
// IDLE instead of ARMED, after its queued steps are dropped;
// ARMED as stock.  Task context.
//
// The timer is taken out of the list first, so mcb_event
// cannot run while the state is tested and changed.  Before, the queue
// was aborted while the timer was still listed (mcb_event could push up
// to MCB_PUSH_MAX chunks onto the idle stepper; F5 reported that as a
// false STARVED), and the
// MCB_F_ABORT read-modify-write could land after FINISHING had already
// gone to ARMED, where the next start cleared it and the abort was lost.
// FINISHING and ABORTING put the timer back with its pending waketime
// unchanged.  In IDLE and ERROR the timer is not in the list, and
// sched_del_timer of an unlisted timer changes nothing.
void
command_mcb_auto_abort(uint32_t *args)
{
    struct mcb_auto *m = oid_lookup(args[0], command_mcb_config);

    sched_del_timer(&m->time);            // mcb_event cannot run below here
    switch (m->state) {
    case MCB_RUNNING:
        // The queue is aborted only when the feed pushed
        // its lead-in step (as mcb_stop_feed); before it the feed queued
        // nothing, and an abort would set the host's step clock to now and
        // free moves the host queued itself.
        // The dropped steps leave the step count
        // (MCB_QUERY steps_cycle).
        if (m->primed)
            mcb_drop_queue(m);
        m->state = MCB_ABORTING;
        m->wait_start = timer_read_time();
        m->time.waketime = m->wait_start + MCB_FINISH_TICKS;
        sched_add_timer(&m->time);
        break;
    case MCB_FINISHING:
        // Feed steps still queued are dropped
        // first, so the de-energise below never runs under them; the
        // FINISHING tick then restores the clock on the idle stepper and
        // sends DONE, with the dropped steps taken out of its count,
        // then goes IDLE.  Without the lead-in step the
        // feed queued nothing, so nothing is dropped.
        if (m->primed)
            mcb_drop_queue(m);
        m->feed_flags |= MCB_F_ABORT;     // DONE as stock, then idle
        /* fall through */
    case MCB_ABORTING:
        sched_add_timer(&m->time);        // pending waketime unchanged
        break;
    case MCB_ARMED:
        m->state = MCB_IDLE;              // timer stays out, as stock
        break;
    default:
        break;                            // IDLE, ERROR: timer not listed
    }
    // FW-26: not under the host's own move
    // after a preempt.  An ARMED object goes IDLE here with its timer out,
    // so host silence does not de-energise a pin left on this way (see
    // pad_29 in the struct).
    if (!m->pad_29[0])
        mcb_deenergise(m);                // FW-2: not under another feed
}
#else
#line 1040
void
command_mcb_auto_abort(uint32_t *args)
{
    struct mcb_auto *m = oid_lookup(args[0], command_mcb_config);

    if (m->state == MCB_RUNNING) {
        uint32_t sargs[1] = { m->stepper_oid };
        command_stepper_abort(sargs);
        // Written directly rather than through sched_del/add_timer: the timer
        // is still in the scheduler's list, so this races the scheduler and
        // relies on the 32-bit store being atomic.  It also means the abort
        // report is emitted by the timer, not by this command.  The original
        // reads the clock before it stores the new state (0x0800a514..
        // 0x0800a526), which is this statement order.
        uint32_t when = timer_read_time() + MCB_FINISH_TICKS;
        m->state = MCB_ABORTING;
        m->time.waketime = when;
    } else if (m->state == MCB_ARMED) {
        m->state = MCB_IDLE;
        sched_del_timer(&m->time);
    }
    // In MCB_IDLE, MCB_FINISHING, MCB_ERROR and MCB_ABORTING neither branch
    // runs, so the only thing that happens is the de-energise below and the
    // host gets no acknowledgement of any kind.
    gpio_out_write(m->enable, m->invert);
}
#endif
#line 1066
DECL_COMMAND(command_mcb_auto_abort, "mcb_auto_abort oid=%c");

// Recovered from command_set_limit_a @0x08009b90.
// The limit switch is wired to the box's own MCU, not to this one; the host
// relays its state here.  Only the debounce in mcb_event() consumes it.
void
command_set_limit_a(uint32_t *args)
{
    struct mcb_auto *m = oid_lookup(args[0], command_mcb_config);
#if CONFIG_QIDI_BOX_FIXES
    // FW-35: a low and a high between two
    // timer ticks looked like no change, so the debounce ran on and the low
    // did not end the hold of a preempt.  A change is marked here and the
    // next tick stamps it; the clock stamp stays with the tick, so the start
    // timing is unchanged.
    uint8_t v = args[1] != 0;
    irqstatus_t flag = irq_save();
    if (v != m->limit_a) {
        m->limit_a = v;
        m->last_limit_a = 2;    // matches neither level
        if (!v)
            m->feed_flags &= ~MCB_F_HOLD;
    }
    irq_restore(flag);
#else
#line 1075
    m->limit_a = args[1] != 0;
#endif
#line 1076
}
DECL_COMMAND(command_set_limit_a, "set_limit_a oid=%c state=%c");


/****************************************************************
 * Shutdown
 ****************************************************************/

// Recovered from the MCB section of the inlined shutdown handlers at
// 0x08009090..0x080090ec.
//
// DEFECT, and the clearest one in the module: the restore sequence sits after
// the foreach_oid loop rather than inside it, so it runs exactly once, with
// 'm' equal to NULL (the compiler materialises the null pointer explicitly -
// "movs r4, #0" at 0x080090b6 - and then loads m->stepper_oid from address
// 0x11, m->enable from 0x5c and m->invert from 0x64).  On this part those
// addresses are inside the flash alias at 0, so the loads do not fault; they
// return bootloader vector-table bytes.  The effects are that
//   - set_last_step_clk / set_next_step_dir are invoked with a stepper oid
//     taken from flash, which will usually trip oid_lookup.part.0
//     from inside the shutdown handler, and
//   - gpio_out_write writes a word to (*(uint32_t *)0x5c) + 0x18, an address
//     derived from a vector-table entry.
// so the stepper enable pin is *not* reliably de-energised on shutdown.  The
// per-oid part that does work is the state reset in the loop.
#if CONFIG_QIDI_BOX_FIXES
// Defect B (DEFECTS.md B; mcb_shutdown inlined at image
// 0x08009090..0x080090ec, NULL pointer at 0x080090b6): stock runs the
// restore once after the loop with m == NULL, calling oid_lookup with a
// stepper oid read from address 0x11 inside a shutdown handler.  Fixed:
// every feed stops and its enable output goes to the de-energised level.
// Nothing here looks an object up: stepper_shutdown() stops and empties
// every stepper, and a failed lookup inside a shutdown handler would
// restart run_shutdown() without end.  Runs from the shutdown list.
void
mcb_shutdown(void)
{
    uint8_t i;
    struct mcb_auto *m;
    foreach_oid(i, m, command_mcb_config) {
        m->state = MCB_IDLE;
        m->report = 0;
        m->err_pending = 0;
        m->pad_29[0] = 0;       // FW-26: shutdown switches the pin off
        if (m->enable.regs)        // set up only by mcb_auto_start
            gpio_out_write(m->enable, m->invert);
        m->owns = 0;
    }
    // Every word of the 256-bit ownership mask.
    for (i = 0; i < ARRAY_SIZE(mcb_feed_steppers); i++)
        mcb_feed_steppers[i] = 0;
}
#else
#line 1101
void
mcb_shutdown(void)
{
    uint8_t i;
    struct mcb_auto *m;

    foreach_oid(i, m, command_mcb_config)
        m->state = MCB_IDLE;

    // Everything below executes with m == NULL.  Reproduced as the machine
    // code has it; see the note above.
    //
    // Two argument arrays, not one reused: the image (inlined into
    // sched_main) builds the set_last_step_clk arguments at sp+24 and the
    // set_next_step_dir arguments at sp+16, in a 36-byte frame; one shared
    // array gives a 28-byte frame with both at sp+16.  The direction array
    // is declared first, which is what puts it at the lower slot.  The
    // image does not show the arrays' names.
    uint32_t dir_args[2], clk_args[2];
    clk_args[0] = m->stepper_oid;
    clk_args[1] = saved_step_clk;
    command_set_last_step_clk(clk_args);
    dir_args[0] = m->stepper_oid;
    dir_args[1] = saved_dir != 0;
    command_set_next_step_dir(dir_args);
    gpio_out_write(m->enable, m->invert);
}
#endif
#line 1128
DECL_SHUTDOWN(mcb_shutdown);
#if CONFIG_QIDI_BOX_FIXES
#line 30001

// Defect O (mcb_event, image 0x0800b718, sends from
// SysTick, where console_sendf updates transmit_pos unprotected and drops a
// message that does not fit).  Fixed: the auto-feed's messages are sent
// here, in task context, with the stock formats plus MCB_ERROR.  The
// report state is copied and cleared with interrupts off; a message is
// sent only when the transmit buffer has MCB_REPORT_ROOM bytes free,
// otherwise it stays pending and the task wakes itself, so an MCB_DONE is
// never dropped.
//
// Order per object: DONE,
// ABORT, error codes (MCB_ERR followed by MCB_ERROR), STATE 4, ARMED
// (STATE 1), RUNNING (STATE 2), IDLE (STATE 0).  That is the event order
// because of the rules where reports are queued:
//  - a RUNNING is queued only when no RUNNING, DONE or ABORT is unsent
//    (mcb_event_body, ARMED), so an unsent DONE / ABORT is always of an
//    earlier feed than an unsent RUNNING;
//  - a feed's own DONE / ABORT is queued only after its RUNNING and the
//    ARMED before it were sent (FINISHING / ABORTING wait while they are
//    unsent), or, in mcb_preempt_stepper, after an unsent RUNNING / ARMED
//    was cleared (superseded by the state the preempt reports);
//  - ARMED (mcb_auto_start, re-arm after a preempt) precedes the RUNNING
//    of its session, and mcb_auto_start clears unsent RUNNING, STATE 4,
//    IDLE and ARMED;
//  - STATE 4 (a rejected mcb_auto_start) and IDLE (host silence, end of a
//    preempted ABORTING) are final states; only a new mcb_auto_start leaves
//    them, and it clears them.
// Error codes carry no time; their place only changes the order of the
// host's respond_info lines.
// The largest MCB pair, framed, plus 64, the
// largest encoder maximum, so a command reply in the same pass still fits
// (as REPORT_ROOM in box_fix_report.c).
#define MCB_REPORT_ROOM (48 + 64)

// A host
// queue_step, set_next_step_dir, reset_step_clock or stepper_abort on a
// stepper an auto-feed owns calls this first, instead of mixing host and
// feed moves in one queue (or, for reset_step_clock, shutting the printer
// down).  The feed's timer is taken out, the feed is ended (mcb_stop_feed:
// queued steps dropped and taken out of the step count, clock and
// direction given back) and counted as feed_preempt, reported as MCB_ERROR
// PREEMPT.
//  - The enable output is not touched; the host's own
//    move, which follows at once, needs the driver.
//  - The object goes back to ARMED (MCB_STATE 1, timer
//    re-added), not IDLE, so auto-feed keeps working for the rest of the
//    host session; the start gate (idle stepper, whole pool free) keeps
//    the next feed from starting under queued host moves.  A feed that was
//    FINISHING has played its profile and still sends its MCB_DONE first;
//    one that was ABORTING, or FINISHING after an mcb_auto_abort, sends
//    the MCB_ABORT / MCB_DONE the host asked for and goes IDLE (MCB_STATE
//    0), as the timer would have.
//  - An unsent RUNNING or ARMED of this feed is cleared
//    before DONE / ABORT is queued; the state reported here supersedes it.
// Task context.
int
mcb_preempt_stepper(uint8_t stepper_oid)
{
    uint8_t i;
    struct mcb_auto *m;
    // FW-36: 1 only when a feed is ended; a
    // feed that finished by itself before this call is not one
    int ended = 0;
    foreach_oid(i, m, command_mcb_config) {
        if (m->stepper_oid != stepper_oid)
            continue;
        // FW-24: the state was read with the
        // timer still running, which could move RUNNING to FINISHING (the
        // MCB_DONE was then lost) or FINISHING to ARMED / IDLE before the
        // timer was taken out.  The read and the removal are now one
        // interrupts-off section, and an object with no feed keeps its timer.
        irqstatus_t flag = irq_save();
        uint8_t s = m->state;
        if (s != MCB_RUNNING && s != MCB_FINISHING && s != MCB_ABORTING) {
            irq_restore(flag);
            continue;                     // timer left as it is
        }
        sched_del_timer(&m->time);        // mcb_event cannot run below here
        irq_restore(flag);
        box_faults.feed_preempt++;
        ended = 1;
        mcb_error(m, MCB_E_PREEMPT);
        mcb_stop_feed(m, 0);
        // FW-26: the enable pin was left for
        // the host, which mcb_auto_abort and mcb_auto_start now honour.  If
        // this object is aborted while ARMED, or ends IDLE below, it has no
        // timer, so host silence does not de-energise it.
        m->pad_29[0] = 1;
        // timer out of the list: nothing else writes report here
        m->report &= ~(MCB_REP_RUNNING | MCB_REP_ARMED);
        // An earlier DONE or ABORT still unsent is not overwritten (as in
        // mcb_event_body); the feed's end is then reported by PREEMPT.
        if (s == MCB_FINISHING && !(m->report & MCB_REP_DONE)) {
            mcb_done(m);
        } else if (s == MCB_ABORTING && !(m->report & MCB_REP_ABORT)) {
            m->report_now = timer_read_time();
            mcb_report(m, MCB_REP_ABORT);
        }
        if (s == MCB_ABORTING || (m->feed_flags & MCB_F_ABORT)) {
            mcb_report(m, MCB_REP_IDLE);
            m->state = MCB_IDLE;
            continue;
        }
        // re-armed as at the end of a feed (FINISHING -> ARMED); the BUSY
        // wait of the next start begins at its own first busy tick; the
        // hold set by the preempt keeps it from starting until limit A has
        // gone inactive once
        m->feed_flags = MCB_F_HOLD;
        m->state = MCB_ARMED;
        mcb_report(m, MCB_REP_ARMED);
        uint32_t rest = m->rest_ticks ? m->rest_ticks : MCB_DEFAULT_REST;
        m->time.waketime = rest + timer_read_time();
        sched_add_timer(&m->time);
    }
    return ended;
}

// FW-1: take a stepper for a host command.
// A command that tested mcb_feed_owns() and disabled interrupts afterwards
// left a gap in which a feed's timer could take the stepper.  This returns
// with interrupts OFF and no feed owning the stepper; ownership is taken
// only by the feed timer, so none can appear until the caller enables
// interrupts.  Returns 1 when a feed was ended on the way.
// The loop ends: mcb_preempt_stepper() leaves an object IDLE, or ARMED with
// MCB_F_HOLD, which only limit A going inactive clears (a host command,
// not processed while this task loops), so each object is ended at most
// once per call.  Task context.
int
mcb_claim_stepper(uint8_t stepper_oid)
{
    int preempted = 0;
    for (;;) {
        irq_disable();
        if (!mcb_feed_owns(stepper_oid))
            return preempted;
        irq_enable();
        // FW-36: counted only when a feed
        // was ended here
        preempted |= mcb_preempt_stepper(stepper_oid);
    }
}

// noinline keeps this task's locals and its sendf/output
// frames out of run_tasks, so they are on the stack only while this task
// runs, not under every other task's call chain.
void noinline
mcb_report_task(void)
{
    if (!sched_check_wake(&mcb_report_wake))
        return;
    uint8_t i, again = 0;
    struct mcb_auto *m;
    foreach_oid(i, m, command_mcb_config) {
        while (m->report || m->err_pending) {
            if (console_tx_room() < MCB_REPORT_ROOM) {
                again = 1;
                break;
            }
            irq_disable();
            uint8_t rep = m->report, limit = m->report_limit, code = 0;
            uint16_t errs = m->err_pending;
            uint32_t steps = m->report_steps, now = m->report_now;
            // DONE, ABORT, errors, STATE4, ARMED,
            // RUNNING, IDLE
            if (rep & MCB_REP_DONE) {
                rep = MCB_REP_DONE;
            } else if (rep & MCB_REP_ABORT) {
                rep = MCB_REP_ABORT;
            } else if (errs) {
                code = __builtin_ctz(errs);
                m->err_pending &= ~(1 << code);
                rep = 0;
            } else if (rep & MCB_REP_STATE4) {
                rep = MCB_REP_STATE4;
            } else if (rep & MCB_REP_ARMED) {
                rep = MCB_REP_ARMED;
            } else if (rep & MCB_REP_RUNNING) {
                rep = MCB_REP_RUNNING;
            } else {
                rep = MCB_REP_IDLE;
            }
            m->report &= ~rep;
            irq_enable();
            if (code) {
                sendf("MCB_ERR oid=%c", m->oid);
                sendf("MCB_ERROR oid=%c code=%c", m->oid, code);
            } else if (rep == MCB_REP_DONE)
                sendf("MCB_DONE oid=%c steps=%u limit_state=%c"
                      , m->oid, steps, limit);
            else if (rep == MCB_REP_ABORT)
                sendf("MCB_ABORT oid=%c now=%u", m->oid, now);
            else if (rep == MCB_REP_STATE4)
                sendf("MCB_STATE oid=%c state=%c", m->oid, MCB_ERROR);
            else if (rep == MCB_REP_ARMED)
                sendf("MCB_STATE oid=%c state=%c", m->oid, MCB_ARMED);
            else if (rep == MCB_REP_RUNNING)
                sendf("MCB_STATE oid=%c state=%c", m->oid, MCB_RUNNING);
            else                              // stock MCB_STATE format
                sendf("MCB_STATE oid=%c state=%c", m->oid, MCB_IDLE);
        }
    }
    if (again)
        sched_wake_task(&mcb_report_wake);
}
DECL_TASK(mcb_report_task);
#endif
#line 1129
