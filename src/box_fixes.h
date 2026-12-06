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
    // low-water mark is set once at finalize and kept across shutdowns
    // (critique #6), so peak host use survives a shutdown.
    uint16_t moves_free, moves_free_min;
    // Counters added by fix design v3, appended after moves_free_min.
    // Growing mcb[] from 9 to 11 entries moved mcb_cyc_max, moves_free and
    // moves_free_min by 8 bytes; take debug_read addresses from nm (design
    // v4 section 3, G1-8).
    uint32_t tx_drop;                        // v3-6: USB messages dropped
    uint32_t i2c_clear;                      // v3-3: I2C bus clears run
    uint32_t i2c_clear_skip;                 // critique #3: clear refused
    uint32_t i2c_sda_low;                    // B10: soft I2C SDA stuck low
    uint32_t rfid_sak;                       // B8: SAK answer length odd
    uint32_t dfu_ignored;                    // critique #13: 1200-baud request
    uint32_t dout_late, pwm_late;            // v3-16: safe ends, soft/hard PWM
    uint8_t dout_late_oid, pwm_late_oid;     // v3-16: oid of the latest one
};
extern struct box_fault_counts box_faults;
uint32_t box_fault_mcb_sum(void);

// MCB_ERROR codes (E, design section E.3).  Kept here because the report
// task prints the STARVED count on its own.
// v3-1 / critique #2: NOPOOL (9) is a feed whose own move pool was empty
// at a push, or was still not full when a start had waited 2 s on an idle
// stepper.  Critique #12, design v4 item 2: PREEMPT (10) is a feed ended
// because a host stepper command (queue_step, set_next_step_dir,
// reset_step_clock, stepper_abort) or mcb_config_stepper took the stepper
// it drove.
enum { MCB_E_START = 1, MCB_E_PROFILE, MCB_E_RATE, MCB_E_BUSY, MCB_E_STARVED
       , MCB_E_FINISH, MCB_E_HOST, MCB_E_DISCARD, MCB_E_NOPOOL
       , MCB_E_PREEMPT };

// J: a clamp counts as a fault only when it moves the event by more than
// the dispatcher's own busy window (TIMER_REPEAT_TICKS, 100 us).
#define LATE_TICKS timer_from_us(100)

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
// v3-15 (critique C-4): step timers never reach this test:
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
// callers).  Entries of the auto-feed pools (v3-1) are not counted here.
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

// E: bit n set while stepper oid n is driven by an auto-feed.  Design v4
// item 11 (G1-7): one bit for each of the 256 possible oids (oids are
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

// v3-1 / critique #2: one private move pool per auto-feed object.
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

// Critique #5: bytes of dynamic memory left unallocated directly below
// the stack (_stack_start).  box_fix_report.c paints them and reports a
// stack that reached into them; the move pools end above them.
#define BOX_STACK_GUARD 256

// Critique #12, design v4 items 2 and 12: end the auto-feed that drives
// stepper oid (box_autofeed.c) before a host queue_step, set_next_step_dir,
// reset_step_clock or stepper_abort on it.  Called only when
// mcb_feed_owns(oid).  Task context.
void mcb_preempt_stepper(uint8_t stepper_oid);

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
// Critique v4 #6: returns the number of steps it dropped (the loaded
// move's remainder plus the counts of the freed moves).
uint32_t stepper_abort_queue(uint8_t oid);
// Design v4 item 3, critique v4 #5: re-time an idle stepper that is not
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
