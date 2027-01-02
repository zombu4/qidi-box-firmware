// Fault counters of the fixed build and the task that reports them as
// output lines: nothing before finalize, the boot reset flags once, then a
// line only when a counter changed, at most once per hold time (1 s, then
// 10 s, then 60 s while counters keep rising; back to 1 s after a quiet
// minute), and only when the transmit buffer has room to spare for the
// autofeed's reports.  The third line (box_fault3) follows in the next
// pass of the task, with its own room check.
//
// Compiled only with CONFIG_QIDI_BOX_FIXES (src/Makefile).  Defect letters
// are those of DEFECTS.md; this file reports the counters of
// A, E, I, J, K and N, the counters of the later fixes, and
// the stack high-water mark of the 2048-byte stack the fixed build uses
// (raised from 1024), measured down into the
// BOX_STACK_GUARD bytes below the stack.
//
// FW-21: rfid= of box_fault is the sum of the reader waits and the hardware
// SPI waits that ran out; no separate field, so the message formats and the
// dictionary stay as they are.
//
// Context: box_stack_paint runs once from the init list (thread context,
// interrupts enabled, before any task); box_fault_report_task is a task.
// Neither runs in timer context.

#include "autoconf.h" // CONFIG_STACK_SIZE
#include "board/irq.h" // irq_save
#include "board/misc.h" // timer_read_time
#include "command.h" // output
#include "sched.h" // DECL_TASK, DECL_INIT
#include "box_fixes.h" // box_faults

struct box_fault_counts box_faults;
extern uint32_t _stack_start;
#define STACK_PAINT 0x5aa5a55aU
// Room the task needs before it sends, derived from the
// encoder maxima of compile_time_request.c: box_fault 47 bytes (8 x %u),
// box_fault2 57 bytes (10 x %u: 42 measured for 7, plus 5 per %u), plus 64,
// the largest encoder maximum of any reply, so a reply produced in the
// same pass still fits.  box_fault3 and the one-time stack warning
// (2 x %u, 17 bytes) go out in the next pass against REPORT_ROOM3.
// sout= and soid= are part of box_fault3, so it is
// 11 x %u, 5 + 2 + 55 = 62 bytes (9 x %u and 52 without them).
#define REPORT_ROOM (47 + 57 + 64)
#define REPORT_ROOM3 (62 + 17 + 64)

// Sum of all MCB_ERROR occurrences (codes 1..10).
uint32_t
box_fault_mcb_sum(void)
{
    uint32_t sum = 0;
    uint_fast8_t i;
    for (i = 1; i < sizeof(box_faults.mcb) / sizeof(box_faults.mcb[0]); i++)
        sum += box_faults.mcb[i];
    return sum;
}

// Lowest word box_stack_used() looks at: the bottom of the guard band that
// alloc_chunk leaves free below the stack.
static uint32_t *
box_stack_floor(void)
{
    // The linker symbol is an address, not an object: compute on the integer
    // value so the compiler does not treat it as a one-word array.
    return (uint32_t *)((uintptr_t)&_stack_start - BOX_STACK_GUARD);
}

// Fill the unused part of the stack and the guard band below it with a
// pattern, leaving 16 words below the current stack pointer alone, so that
// box_stack_used() can find the deepest point the stack has reached since
// boot.
void
box_stack_paint(void)
{
    uint32_t *p = box_stack_floor(), *sp;
    asm volatile("mov %0, sp" : "=r"(sp));
    while (p < sp - 16)
        *p++ = STACK_PAINT;
}
DECL_INIT(box_stack_paint);

// Bytes of the stack used at its deepest point so far.  Above
// CONFIG_STACK_SIZE the stack has written into the guard band: no move
// entry is damaged yet, and it is reported.
static uint16_t
box_stack_used(void)
{
    uint32_t *p = box_stack_floor();
    while (*p == STACK_PAINT)
        p++;
    return CONFIG_STACK_SIZE + BOX_STACK_GUARD
        - (uint16_t)((uint32_t)p - (uint32_t)box_stack_floor());
}

// noinline keeps this task's locals and its output()
// varargs frame out of run_tasks, so they are on the stack only while
// this task runs, not under every other task's call chain.
void noinline
box_fault_report_task(void)
{
    static uint32_t last_sum, last_check;
    static uint16_t last_min = 0xffff;
    static uint8_t booted, quiet_s, hold_s, wait_s, line3, stack_warned;
    if (!is_finalized())
        return;
    if (line3) {
        // The second half of a report: box_fault3, and the stack warning
        // once.  Tried on every pass until there is room.
        if (console_tx_room() < REPORT_ROOM3)
            return;
        line3 = 0;
        uint16_t used = box_stack_used();
        if (!stack_warned && used > CONFIG_STACK_SIZE) {
            stack_warned = 1;
            output("!!warnning:stack used %u of %u bytes, guard band reached"
                   , used, CONFIG_STACK_SIZE);
        }
        // sout= / soid=: a static output whose
        // max_duration window ran out, and the oid of the latest one.
        output("box_fault3 clrs=%u sda=%u sak=%u dfu=%u fmiss=%u dout=%u"
               " doid=%u pwm=%u poid=%u sout=%u soid=%u"
               , box_faults.i2c_clear_skip, box_faults.i2c_sda_low
               , box_faults.rfid_sak, box_faults.dfu_ignored
               , move_pool_in_use(), box_faults.dout_late
               , box_faults.dout_late_oid, box_faults.pwm_late
               , box_faults.pwm_late_oid, box_faults.sout_late
               , box_faults.sout_late_oid);
        return;
    }
    uint32_t now = timer_read_time();
    // Unsigned elapsed time: after a long tx
    // stall the next check is at most 1 s late (an alias of a 51.1 s
    // multiple defers by under 1 s); the signed test read "not yet" for
    // 25.6 s once the gap passed 2^31 ticks.
    if (booted && now - last_check < timer_from_us(1000000))
        return;                           // the rest runs once per second
    if (console_tx_room() < REPORT_ROOM)
        return;                           // tried again on the next pass
    last_check = now;
    if (!booted) {
        booted = 1;
        hold_s = 1;
        output("box_fault boot csr=%u", reset_csr >> 24);
        return;
    }
    // FW-17: sout_late was left out, so a
    // static output timeout on its own started no report.
    uint32_t sum = box_faults.late_timer + box_faults.late_resched
        + box_faults.late_step + box_faults.i2c_fail + box_faults.rfid_fail
        + box_faults.moves_wait + box_faults.feed_conflict
        + box_faults.feed_preempt + box_fault_mcb_sum()
        + box_faults.tx_drop + box_faults.i2c_clear
        + box_faults.i2c_clear_skip + box_faults.i2c_sda_low
        + box_faults.rfid_sak + box_faults.dfu_ignored
        + box_faults.dout_late + box_faults.pwm_late + box_faults.sout_late
        + box_faults.spi_fail;                  // FW-21
    uint16_t moves_min = box_faults.moves_free_min;
    // Every new low of the host pool is reported (mv=), not
    // only one below 64, so the peak host use reaches klippy.log
    // without a debug_read; a stack that reached its guard band is
    // reported as well.
    int low = moves_min < last_min
              || (!stack_warned && box_stack_used() > CONFIG_STACK_SIZE);
    if (wait_s)
        wait_s--;
    if (sum == last_sum && !low) {
        if (quiet_s < 60 && ++quiet_s == 60)
            hold_s = 1;                   // a quiet minute: back to 1 s
        return;
    }
    quiet_s = 0;
    if (wait_s)
        return;
    last_sum = sum;
    last_min = moves_min;
    wait_s = hold_s;
    hold_s = hold_s == 1 ? 10 : 60;
    uint32_t tick_us = CONFIG_CLOCK_FREQ / 1000000;
    output("box_fault t=%u/%uus r=%u/%uus s=%u i2c=%u rfid=%u mv=%u"
           , box_faults.late_timer, box_faults.late_timer_max / tick_us
           , box_faults.late_resched, box_faults.late_resched_max / tick_us
           , box_faults.late_step, box_faults.i2c_fail
           , box_faults.rfid_fail + box_faults.spi_fail, moves_min);
    // txd= USB messages dropped, clr= I2C bus clears, nop=
    // MCB_ERROR NOPOOL occurrences.
    output("box_fault2 wait=%u conf=%u pre=%u mcb=%u starve=%u cyc=%u stk=%u"
           " txd=%u clr=%u nop=%u"
           , box_faults.moves_wait, box_faults.feed_conflict
           , box_faults.feed_preempt, box_fault_mcb_sum()
           , box_faults.mcb[MCB_E_STARVED], box_faults.mcb_cyc_max
           , box_stack_used(), box_faults.tx_drop, box_faults.i2c_clear
           , box_faults.mcb[MCB_E_NOPOOL]);
    line3 = 1;                            // box_fault3 in the next pass
}
DECL_TASK(box_fault_report_task);
