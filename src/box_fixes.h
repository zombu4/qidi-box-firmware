#ifndef __BOX_FIXES_H
#define __BOX_FIXES_H
// Declarations shared by the QIDI Box defect fixes (CONFIG_QIDI_BOX_FIXES).
//
// Every source file includes this header only inside an
// "#if CONFIG_QIDI_BOX_FIXES" block, so the stock build never sees it.  The
// defect letters below are those of DEFECTS.md.

#include <stdint.h> // uint32_t
#include "board/gpio.h" // struct i2c_config
#include "board/misc.h" // timer_from_us

// Fault counters of the fixed build, reported by box_fix_report.c.  All
// counters only ever count up; the *_max fields hold the largest lateness
// seen, in timer ticks.
struct box_fault_counts {
    uint32_t late_timer, late_timer_max;     // J: sched_add_timer clamp
    uint32_t late_resched, late_resched_max; // J: SysTick dispatch, > 1 ms
    uint32_t late_step;                      // J: stepper wake time clamps
    uint32_t i2c_fail;                       // K: failed I2C transfers
    uint32_t rfid_fail;                      // N: reader wait expired
    uint32_t moves_wait;                     // A: move_alloc found no entry
    uint32_t feed_conflict;                  // E: host queue_step on a feed
    uint32_t feed_preempt;                   // E: a command ended a feed
    uint32_t mcb[11];                        // E: MCB_ERROR codes 1..10
    uint32_t mcb_cyc_max;                    // A: longest mcb_event, cycles
    // A: free entries of the host move pool and their low-water mark.  The
    // low-water mark is set once at finalize and kept across shutdowns,
    // so peak host use survives a shutdown.
    uint16_t moves_free, moves_free_min;
    // Further counters, appended after moves_free_min.
    // Growing mcb[] from 9 to 11 entries moved mcb_cyc_max, moves_free and
    // moves_free_min by 8 bytes; take debug_read addresses from nm.
    //
    uint32_t tx_drop;                        // USB messages dropped
    uint32_t i2c_clear;                      // I2C bus clears run
    uint32_t i2c_clear_skip;                 // clear refused
    uint32_t i2c_sda_low;                    // soft I2C SDA stuck low
    uint32_t rfid_sak;                       // SAK answer length odd
    uint32_t dfu_ignored;                    // 1200-baud request
    uint32_t dout_late, pwm_late;            // safe ends, soft/hard PWM
    uint8_t dout_late_oid, pwm_late_oid;     // oid of the latest one
    // Defect H: a static output whose max_duration
    // window ran out, and the oid of the latest one.  Appended after the two
    // uint8 oids, so every field above keeps the address nm reports for it.
    // A separate counter rather than a reuse of dout_late: a static output is
    // a different object type, and folding the two together would make the
    // dout= / doid= report name an object that never had the fault.
    uint32_t sout_late;
    uint8_t sout_late_oid;
    // FW-21: hardware SPI waits that ran out (klipper/src/stm32/spi.c).
    // Appended last, so every field above keeps its address.
    uint32_t spi_fail;
};
extern struct box_fault_counts box_faults;
uint32_t box_fault_mcb_sum(void);

// MCB_ERROR codes (E).  Kept here because the report
// task prints the STARVED count on its own.  F6 (2026-12-07): STARVED is
// no longer raised (one chunk per tick, as stock, runs the stepper dry
// between ticks by design); the code keeps its number so later codes keep
// theirs, and box_fault2 keeps its starve= field (always 0).
// NOPOOL (9) is a feed whose own move pool was empty
// at a push, or was still not full when a start had waited 2 s on an idle
// stepper.  PREEMPT (10) is a feed ended
// because a host stepper command (queue_step, set_next_step_dir,
// reset_step_clock, stepper_abort) or mcb_config_stepper took the stepper
// it drove.
enum { MCB_E_START = 1, MCB_E_PROFILE, MCB_E_RATE, MCB_E_BUSY, MCB_E_STARVED
       , MCB_E_FINISH, MCB_E_HOST, MCB_E_DISCARD, MCB_E_NOPOOL
       , MCB_E_PREEMPT };

// J: a clamp counts as a fault only when it moves the event by more than
// the dispatcher's own busy window (TIMER_REPEAT_TICKS, 100 us).
#define LATE_TICKS timer_from_us(100)

// The Box's own floor on an output's dead-man
// window (max_duration of config_digital_out and config_pwm_out).
//
// The window is not what protects the heater.  That is the Box's own ADC
// range check (adccmds.c, try_shutdown("ADC out of range")) against the
// 130 C maximum the printer gives the two heater-element thermistors; it
// runs on the Box's own timer, so it still works when the host is silent.
// The window only decides how long a silent host leaves a pin at its last
// setting, and on this printer only a heater ever gets a non-zero value
// (every other setup_max_duration caller in the host's klippy/extras
// passes 0., which means "no limit" and is not raised here).  The host
// asks for 5 s and refreshes at 3.75 s, which a busy host can miss.
//
// Why 10 s and not 20 s: times are compared as signed 32-bit tick counts
// (timer_is_before), so what must stay below 2^31 ticks is the difference
// of the two compared times, not the window on its own.  At 84 MHz that
// leaves 25.57 s minus the window as headroom: 10 s leaves 15.57 s, more
// than the window itself, while 20 s would leave only 5.57 s.  With 20 s a
// host clock further behind than that flips the DF_CHECK_END compare in
// digital_out_event, DF_SAFE_END is set, and the pin is held at its
// current level for the rest of the window - a late command holding the
// heater on, the very failure the floor exists to prevent.
#define BOX_MIN_MAX_DURATION (10u * CONFIG_CLOCK_FREQ)

// FW-33: the window had no upper bound, and
// a long one made end = now + max_duration lie 2^31 ticks (25.57 s at
// 84 MHz) or more ahead, which the signed timer compare reads as past, so
// sched_add_timer clamped it to "now".  The bound keeps end below that; the
// rest is margin for lateness and queued clocks.
#define BOX_MAX_MAX_DURATION 0x60000000u        // 19.17 s at 84 MHz
_Static_assert(BOX_MIN_MAX_DURATION < BOX_MAX_MAX_DURATION
               , "max_duration bounds");

// 0 keeps its meaning, "no limit", and is never changed.
static inline uint32_t
box_floor_max_duration(uint32_t max_duration)
{
    if (max_duration && max_duration < BOX_MIN_MAX_DURATION)
        return BOX_MIN_MAX_DURATION;
    if (max_duration > BOX_MAX_MAX_DURATION)
        return BOX_MAX_MAX_DURATION;
    return max_duration;
}

// J (sched_add_timer, image 0x08008254): late = now - waketime.  The
// maximum is tracked on every clamp, the counter only above LATE_TICKS.
static inline void
box_fault_late_timer(int32_t late)
{
    if (late > 0 && (uint32_t)late > box_faults.late_timer_max)
        box_faults.late_timer_max = late;
    if (late > (int32_t)LATE_TICKS)
        box_faults.late_timer++;
}

// J (SysTick dispatch, image 0x0800dbbc): diff = next - now of the timer
// that is being re-run.  Counted where upstream shut down with
// "Rescheduled timer in the past" (diff below -1000 us); the maximum
// lateness is tracked for every negative diff that reaches the test.
// Step timers never reach this test:
// stepper_event_edge and stepper_load_next raise a late waketime to
// now + 175 ticks before the dispatcher computes diff, so their lateness
// is counted in late_step.
static inline void
box_fault_late_resched(int32_t diff)
{
    if (diff < 0 && (uint32_t)-diff > box_faults.late_resched_max)
        box_faults.late_resched_max = -diff;
    if (diff < -(int32_t)timer_from_us(1000))
        box_faults.late_resched++;
}

// J (stepper_load_next, image 0x0800b424 and 0x0800b458;
// stepper_event_edge, image 0x0800db1c): moved = how far the clamp pushed
// the wake time forward.
static inline void
box_fault_late_step(uint32_t moved)
{
    if (moved > LATE_TICKS)
        box_faults.late_step++;
}

// K: one failed I2C transfer.
static inline void
box_fault_i2c(void)
{
    box_faults.i2c_fail++;
}

// N: one RFID reader wait that ran out.
static inline void
box_fault_rfid(void)
{
    box_faults.rfid_fail++;
}

// A: free-entry accounting of the host move pool.  Both run with
// interrupts masked (move_alloc saves them; move_free requires it of its
// callers).  Entries of the auto-feed pools are not counted here.
static inline void
box_move_taken(void)
{
    uint16_t n = --box_faults.moves_free;
    if (n < box_faults.moves_free_min)
        box_faults.moves_free_min = n;
}

static inline void
box_move_returned(void)
{
    box_faults.moves_free++;
}

// I: RCC->CSR as found at boot (armcm_reset.c).
extern uint32_t reset_csr;

// O: free bytes in the USB transmit buffer (usb_cdc.c).
int console_tx_room(void);

// E: bit n set while stepper oid n is driven by an auto-feed.  There is
// one bit for each of the 256 possible oids (oids are
// uint8_t); bit oid & 31 of word oid >> 5.  A 32-bit load is atomic, so the
// test needs no interrupt masking.
extern uint32_t mcb_feed_steppers[8];

static inline int
mcb_feed_owns(uint8_t oid)
{
    return (mcb_feed_steppers[oid >> 5] >> (oid & 31)) & 1;
}

// A: move queue (basecmd.c).
int is_finalized(void);

// One private move pool per auto-feed object.
// move_pool_reserve (configuration time, refused after finalize) returns
// a pool of count entries that move_finalize allocates ahead of the host
// pool; move_free returns every entry to the pool its address lies in.
// move_pool_alloc never waits (NULL when the pool is empty);
// move_pool_full is 1 only when every entry of the pool is free.  Both are
// safe in timer context and in tasks.  move_pool_in_use is the number of
// entries of all pools not free right now (reported as fmiss=).
struct move_pool;
struct move_pool *move_pool_reserve(uint16_t count);
void *move_pool_alloc(struct move_pool *p);
int move_pool_full(struct move_pool *p);
uint32_t move_pool_in_use(void);

// Bytes of dynamic memory left unallocated directly below
// the stack (_stack_start).  box_fix_report.c paints them and reports a
// stack that reached into them; the move pools end above them.
#define BOX_STACK_GUARD 256

// End the auto-feed that drives
// stepper oid (box_autofeed.c) before a host queue_step, set_next_step_dir,
// reset_step_clock or stepper_abort on it.  Called only when
// mcb_feed_owns(oid).  Task context.
// FW-36: returns 1 when it ended a feed, so
// that only a feed really ended is reported as one.
int mcb_preempt_stepper(uint8_t stepper_oid);

// FW-1: returns with interrupts OFF and no
// auto-feed owning stepper_oid, ending feeds with mcb_preempt_stepper() as
// needed; returns 1 when a feed was ended.  The caller does its stepper
// writes and then enables interrupts.  Task context.
int mcb_claim_stepper(uint8_t stepper_oid);

// FW-3: stepper_stop() (stepper.c) reports
// the steps it dropped, and the feed that owns the stepper takes them out
// of its count.  Called with interrupts off.
void mcb_steps_dropped(const void *stepper, uint32_t dropped);
// 1 when oid names this stepper (stepper.c).  oid must be configured.
int stepper_oid_is(uint8_t oid, const void *stepper);

// F: stepper helpers (stepper.c); all of them save and restore the
// interrupt state, so they are safe in timer context and in tasks.
uint32_t stepper_get_last_step_time(uint8_t oid);
int stepper_is_idle(uint8_t oid);
int stepper_set_last_step_time(uint8_t oid, uint32_t clock);
uint8_t stepper_get_next_dir(uint8_t oid);
void stepper_set_next_dir(uint8_t oid, uint8_t dir);
uint_fast16_t stepper_queue_depth(uint8_t oid, uint_fast16_t limit);
int stepper_queue_step_try(struct move_pool *pool, uint8_t oid
                           , uint32_t interval, uint16_t count, int16_t add);
// Returns the number of steps it dropped (the loaded
// move's remainder plus the counts of the freed moves).
uint32_t stepper_abort_queue(uint8_t oid);
// Re-time an idle stepper that is not
// waiting for reset_step_clock; returns how far the clock moved (0 when
// nothing changed).
uint32_t stepper_retime_idle(uint8_t oid, uint32_t now);

// K: I2C transfers that report failure (0 success, -1 failure).
int i2c_read_r(struct i2c_config config, uint8_t reg_len, uint8_t *reg
               , uint8_t read_len, uint8_t *read);
int i2c_write_r(struct i2c_config config, uint8_t write_len, uint8_t *write);
struct i2c_software;
int i2c_software_read_r(struct i2c_software *is, uint8_t reg_len, uint8_t *reg
                        , uint8_t read_len, uint8_t *read);
int i2c_software_write_r(struct i2c_software *is, uint8_t write_len
                         , uint8_t *write);

#endif // box_fixes.h
