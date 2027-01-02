// I2C functions on stm32
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_MACH_STM32F1
#include "board/misc.h" // timer_is_before
#include "command.h" // shutdown
#include "gpio.h" // i2c_setup
#include "internal.h" // GPIO
#include "sched.h" // sched_shutdown
#include "board/irq.h" //irq_disable
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // i2c_read_r, i2c_write_r, box_faults
#endif
#line 14

// Description of one selectable I2C bus: the peripheral block and the two
// GPIO pins (encoded with GPIO(port, num)) that carry SCL and SDA.
struct i2c_info {
    I2C_TypeDef *i2c;
    uint8_t scl_pin, sda_pin;
};

// Bus names the host may select with i2c_setup(); each enumeration value is
// the index into i2c_bus[] below and BUS_PINS_* tells the host which pins
// that entry uses.  i2c3 is present for F2/F4, the H-port pairs for F2/F4x5.
DECL_ENUMERATION("i2c_bus", "i2c1", 0);
DECL_CONSTANT_STR("BUS_PINS_i2c1", "PB6,PB7");
DECL_ENUMERATION("i2c_bus", "i2c1a", 1);
DECL_CONSTANT_STR("BUS_PINS_i2c1a", "PB8,PB9");
DECL_ENUMERATION("i2c_bus", "i2c2", 2);
DECL_CONSTANT_STR("BUS_PINS_i2c2", "PB10,PB11");
#if CONFIG_MACH_STM32F2 || CONFIG_MACH_STM32F4
DECL_ENUMERATION("i2c_bus", "i2c3", 3);
DECL_CONSTANT_STR("BUS_PINS_i2c3", "PA8,PC9");
  #if CONFIG_MACH_STM32F2 || CONFIG_MACH_STM32F4x5
DECL_ENUMERATION("i2c_bus", "i2c2a", 4);
DECL_CONSTANT_STR("BUS_PINS_i2c2a", "PH4,PH5");
DECL_ENUMERATION("i2c_bus", "i2c3a", 5);
DECL_CONSTANT_STR("BUS_PINS_i2c3a", "PH7,PH8");
  #endif
#endif

// Table of buses, indexed by the enumeration values declared above (same
// order).  Entries after the first three depend on CONFIG_MACH_* options.
static const struct i2c_info i2c_bus[] = {
    { I2C1, GPIO('B', 6), GPIO('B', 7) },
    { I2C1, GPIO('B', 8), GPIO('B', 9) },
    { I2C2, GPIO('B', 10), GPIO('B', 11) },
#if CONFIG_MACH_STM32F2 || CONFIG_MACH_STM32F4
    { I2C3, GPIO('A', 8), GPIO('C', 9) },
  #if CONFIG_MACH_STM32F2 || CONFIG_MACH_STM32F4x5
    { I2C2, GPIO('H', 4), GPIO('H', 5) },
    { I2C3, GPIO('H', 7), GPIO('H', 8) },
  #endif
#endif
};
#if CONFIG_QIDI_BOX_FIXES

// The i2c_bus[] entry whose pins i2c_setup actually
// switched to the I2C function, per peripheral (I2C1, I2C2, I2C3 are the
// only peripherals in i2c_bus[]).  It is recorded only where the pins are
// configured, the first setup of a peripheral; a later setup of the same
// peripheral with other pins (i2c1 then i2c1a) configures nothing and
// records nothing, so the bus clear never touches pins the peripheral
// does not own.
static const struct i2c_info *box_i2c_pins[3];

static uint_fast8_t
box_i2c_index(I2C_TypeDef *i2c)
{
    return i2c == I2C1 ? 0 : i2c == I2C2 ? 1 : 2;
}
#endif
#line 56

// The body does nothing unless CONFIG_MACH_STM32F1 is set.  There it drives
// SCL and SDA as open-drain outputs through gpio_peripheral() (value 1 then
// -1 for SDA then SCL, then 1 for both again) before the pins are switched
// to the I2C function by i2c_setup().  Arguments: the SCL and SDA pins.
// Work around stm32 errata causing busy bit to be stuck
static void
i2c_busy_errata(uint8_t scl_pin, uint8_t sda_pin)
{
    if (! CONFIG_MACH_STM32F1)
        return;
    gpio_peripheral(scl_pin, GPIO_OUTPUT | GPIO_OPEN_DRAIN, 1);
    gpio_peripheral(sda_pin, GPIO_OUTPUT | GPIO_OPEN_DRAIN, 1);
    gpio_peripheral(sda_pin, GPIO_OUTPUT | GPIO_OPEN_DRAIN, -1);
    gpio_peripheral(scl_pin, GPIO_OUTPUT | GPIO_OPEN_DRAIN, -1);
    gpio_peripheral(scl_pin, GPIO_OUTPUT | GPIO_OPEN_DRAIN, 1);
    gpio_peripheral(sda_pin, GPIO_OUTPUT | GPIO_OPEN_DRAIN, 1);
}

// Prepare an I2C bus.  Arguments: bus is an index into i2c_bus[] (anything
// out of range calls shutdown("Unsupported i2c bus"), rate is not used in
// the body (the clock is always set for 100 kHz), addr is the 7-bit device
// address.  Only when the peripheral clock is not yet enabled does it enable
// the clock, set SCL/SDA to GPIO_FUNCTION(4) open-drain with pull-up, pulse
// I2C_CR1_SWRST and program CR2, CCR and TRISE from the peripheral clock
// before setting I2C_CR1_PE.  Returns an i2c_config holding the peripheral
// and the address shifted left by one (write form).  Called from the I2C
// command code in the generic part of the firmware.
struct i2c_config
i2c_setup(uint32_t bus, uint32_t rate, uint8_t addr)
{
    // Lookup requested i2c bus
    if (bus >= ARRAY_SIZE(i2c_bus))
        shutdown("Unsupported i2c bus");
    const struct i2c_info *ii = &i2c_bus[bus];
    I2C_TypeDef *i2c = ii->i2c;

    if (!is_enabled_pclock((uint32_t)i2c)) {
        // Enable i2c clock and gpio
        enable_pclock((uint32_t)i2c);
        i2c_busy_errata(ii->scl_pin, ii->sda_pin);
        gpio_peripheral(ii->scl_pin, GPIO_FUNCTION(4) | GPIO_OPEN_DRAIN, 1);
        gpio_peripheral(ii->sda_pin, GPIO_FUNCTION(4) | GPIO_OPEN_DRAIN, 1);
#if CONFIG_QIDI_BOX_FIXES
        box_i2c_pins[box_i2c_index(i2c)] = ii;  // these pins are set up
#endif
#line 99
        // QIDI MODIFICATION: the peripheral is disabled once more before the
        // software-reset pulse.  Upstream writes SWRST then 0; the image
        // (command_i2c_set_bus, into which this function is inlined, at
        // 0x0800c5ac) writes 0, SWRST, 0 - the same three CR1 stores that
        // open the seven-store reset of i2c_reset() below.
        i2c->CR1 = 0;
        i2c->CR1 = I2C_CR1_SWRST;
        i2c->CR1 = 0;

        // Set 100Khz frequency and enable
        uint32_t pclk = get_pclock_frequency((uint32_t)i2c);
        i2c->CR2 = pclk / 1000000;
        i2c->CCR = pclk / 100000 / 2;
        i2c->TRISE = (pclk / 1000000) + 1;
        i2c->CR1 = I2C_CR1_PE;
    }

    return (struct i2c_config){ .i2c=i2c, .addr=addr<<1 };
}

// Arguments: i2c is the peripheral to reset.  Side effects: the seven CR1,
// CR2, CCR, TRISE register writes listed below.  Called from i2c_wait_r,
// i2c_start_r, i2c_wait_stop and i2c_bus_clear (fixed build); from i2c_wait
// and i2c_start (stock).
// Reset the I2C peripheral.  The image carries this write sequence inline, in
// seven places (0x0800ee2e, 0x0800ee66, 0x0800f850, 0x0800f8e8, 0x0800f8fe,
// 0x0800f97c, 0x0800f9b0), always the same seven stores in the same order:
//
//   CR1   = 0                 ; str r3, [r0]       (r3 = 0)
//   CR1   = I2C_CR1_SWRST     ; 0x8000
//   CR1   = 0
//   CR2   = 42                ; 0x2a, offset 4
//   CCR   = 210               ; 0xd2, offset 28
//   TRISE = 43                ; 0x2b, offset 32
//   CR1   = I2C_CR1_PE        ; 1
//
// The three numbers are what i2c_setup() above computes for this chip's
// 42 MHz APB1 clock (pclk / 1000000, pclk / 100000 / 2, pclk / 1000000 + 1):
// the image's own i2c_setup, inlined into command_i2c_set_bus, stores the
// same 42, 210 and 43, and a build of this source folds i2c_setup's
// expressions to those constants too.  The GPIO pins are not touched by the
// reset.
#line 140
static void
i2c_reset(I2C_TypeDef *i2c)
{
    i2c->CR1 = 0;
    i2c->CR1 = I2C_CR1_SWRST;
    i2c->CR1 = 0;
    i2c->CR2 = 42;
    i2c->CCR = 210;
    i2c->TRISE = 43;
    i2c->CR1 = I2C_CR1_PE;
}

// QIDI MODIFICATION, recovered from the Box image at 0x0800edcc (i2c_start),
// 0x0800f7f4 (i2c_read) and 0x0800f924 (i2c_write).
//
// Upstream i2c_wait() is
//
//     static uint32_t
//     i2c_wait(I2C_TypeDef *i2c, uint32_t set, uint32_t clear, uint32_t timeout)
//     {
//         for (;;) {
//             uint32_t sr1 = i2c->SR1;
//             if ((sr1 & set) == set && (sr1 & clear) == 0)
//                 return sr1;
//             if (!timer_is_before(timer_read_time(), timeout))
//                 shutdown("i2c timeout");
//         }
//     }
//
// The image has no such function: every wait is inlined at its caller and a
// timeout is never a shutdown.  The test itself is the same as upstream (SR1
// bit tested first, then the cycle counter: "sub r7, r7, timeout; cmp #0; blt
// keep waiting", e.g. 0x0800ee5a - 0x0800ee64, 0x0800f846 - 0x0800f84e).  Here
// the wait returns 0 when the bits are as wanted; on a timeout it resets the
// peripheral (i2c_reset() above) and returns -1.
//
// The reset belongs inside the wait, at the end of the timeout path, because
// the image reuses the zero of the SR1 test as the value of the first CR1
// store of that reset: at 0x0800ee66 (SB wait, after "ands.w r3, r3, #1; beq"
// at 0x0800edf8) and through "b 0x800ee66" at 0x0800ee86 (ADDR wait, after
// "ands.w r3, r3, #2; beq" at 0x0800ee12) the reset begins "str r3, [r0]"
// with no "movs r3, #0", while the shared reset at 0x0800ee2e, which is also
// reached when SR1 was not just tested, loads "movs r3, #0" first.  A build
// does this only when each wait's own reset directly follows its own SR1
// test; with the reset written once at a call site shared by both waits it
// loads the zero afresh and differs from the image.  i2c_read and i2c_write
// build to the same instructions with the reset here as with it at their
// call sites.
// Arguments: i2c is the peripheral, set and clear are SR1 bit masks that
// must be set and clear respectively, timeout is a timer_read_time() value
// to stay before.  Returns 0 when the condition holds, -1 after a timeout.
static int
i2c_wait(I2C_TypeDef *i2c, uint32_t set, uint32_t clear, uint32_t timeout)
{
    for (;;) {
        uint32_t sr1 = i2c->SR1;
        if ((sr1 & set) == set && (sr1 & clear) == 0)
            return 0;
        if (!timer_is_before(timer_read_time(), timeout)) {
            i2c_reset(i2c);
            return -1;
        }
    }
}

// Start a transfer.  Returns 0 on success and -1 once all retries are used.
//
// Upstream:
//
//     i2c->CR1 = I2C_CR1_START | I2C_CR1_PE;
//     i2c_wait(i2c, I2C_SR1_SB, 0, timeout);               // shutdown on timeout
//     ... DR = addr, ACK ...
//     i2c_wait(i2c, I2C_SR1_ADDR, 0, timeout);             // shutdown on timeout
//     ...
//     if (!(sr2 & I2C_SR2_MSL))
//         shutdown("Failed to send i2c addr");
//
// The image (0x0800edcc, 204 bytes of code and three pool words) runs that
// sequence inside a loop of three attempts (r1 = 3 at 0x0800ede0, "subs r1, #1
// ... bne" at 0x0800ee3a / 0x0800ee46).  Any failed attempt - SB never set, ADDR never set, or MSL
// clear in SR2 - resets the peripheral and tries again from the START write.
// A timeout resets TWICE: once at 0x0800ee66 (the reset inside i2c_wait(),
// shared by both waits) and once more at 0x0800ee2e; a clear MSL bit resets
// once (0x0800ee2e).  The
// deadline in r3 is never recomputed inside the function, so the second and
// third attempt share the deadline of the first: once it has passed, a retry
// that does not see SB set on its very first look gives up at once.
//
// After the third failed attempt (0x0800ee48 - 0x0800ee50) the function calls
// command_sendf with the encoder 0x080103b8 (message id 134, the output
// "!!warnning:%s" of the firmware's dictionary, one string parameter) and the
// string "i2c timeout" (0x08011210), and returns -1 (0xffffffff).  Success
// returns 0 (0x0800ee94).
//
// DEFECT (0x0800ee48): upstream's two shutdowns are gone.  A bus that does
// not answer, or a device that does not take the address, is reported to the
// host as one output line "!!warnning:i2c timeout" and nothing else: no
// shutdown, no i2c_read_response error, no failure code.  A clear MSL (the
// address phase did not make us bus master) is reported with the same text,
// "i2c timeout", although the cause is not a timeout.  "i2c timeout" and
// "Failed to send i2c addr" are not among the 47 static_string_id shutdown
// strings of the firmware's dictionary.
//
// Control flow (QIDI MODIFICATION, 0x0800ee24, 0x0800ee2c, 0x0800ee46): the
// attempt is written as a "retry:" label with "goto fail" after each failed
// wait, "return 0" when MSL is set and the shared reset under "fail:".  The
// image's block order is the evidence: the path through both waits, a clear
// addr bit 0 and a clear MSL bit falls straight into the shared reset and the
// retry branch, while the STOP write ("bne 0x800ee88" at 0x0800ee24, block at
// 0x0800ee88), the success return ("bmi 0x800ee94" at 0x0800ee2c, block at
// 0x0800ee94) and both timeout paths (0x0800ee5a, 0x0800ee7a) are placed
// after the epilogue.  gcc lays the code out that way from this form of the
// source; with the attempt written as a for loop around nested ifs (same
// operations, same order) it places the success return and the SB timeout
// path inline instead.
// Arguments: i2c is the peripheral, addr the address byte written to DR
// (bit 0 set means a read), xfer_len the number of bytes that will follow,
// timeout the deadline passed on to i2c_wait().  Returns 0 or -1 as above.
// Called from i2c_write() and i2c_read().
static int
i2c_start(I2C_TypeDef *i2c, uint8_t addr, uint8_t xfer_len,
          uint32_t timeout)
{
    int tries = 3;
retry:
    i2c->CR1 = I2C_CR1_START | I2C_CR1_PE;
    if (i2c_wait(i2c, I2C_SR1_SB, 0, timeout))
        goto fail;
    i2c->DR = addr;
    if (addr & 0x01)
        i2c->CR1 |= I2C_CR1_ACK;
    if (i2c_wait(i2c, I2C_SR1_ADDR, 0, timeout))
        goto fail;
    irqstatus_t flag = irq_save();
    uint32_t sr2 = i2c->SR2;
    if (addr & 0x01 && xfer_len == 1)
        i2c->CR1 = I2C_CR1_STOP | I2C_CR1_PE;
    irq_restore(flag);
    if (sr2 & I2C_SR2_MSL)
        return 0;
fail:
    i2c_reset(i2c);
    if (--tries)
        goto retry;
    output("!!warnning:%s", "i2c timeout");
    return -1;
}

// Send one byte.
//
// QIDI MODIFICATION (0x0800f850 in i2c_read, 0x0800f97c in i2c_write): upstream
// is "i2c->DR = b; i2c_wait(i2c, I2C_SR1_TXE, 0, timeout);" and shuts down on
// a timeout.  The image waits for TXE (SR1 bit 7, "ands r2, r2, #128") and on
// a timeout resets the peripheral and goes on with the NEXT byte.
//
// DEFECT (0x0800f850, 0x0800f97c): nothing is reported and the transfer is not
// abandoned.  The byte that timed out is lost, no START or address is issued
// again after the reset (there is none inside the byte loop), and the
// remaining bytes are written to DR of a peripheral that has just been reset
// (the image does not show whether it is still bus master after a SWRST).
// The host is told nothing: no message, no shutdown.  The reset is the one at
// the end of i2c_wait()'s timeout path.
// Arguments: i2c is the peripheral, b the byte stored to DR, timeout the
// deadline for the TXE wait.  No return value.  Called from i2c_write() and
// i2c_read() (the register-address phase).
static void
i2c_send_byte(I2C_TypeDef *i2c, uint8_t b, uint32_t timeout)
{
    i2c->DR = b;
    i2c_wait(i2c, I2C_SR1_TXE, 0, timeout);
}

// Read one byte.
//
// QIDI MODIFICATION (0x0800f8e8 - 0x0800f8fc in i2c_read): upstream shuts down
// when RXNE does not come.  The image resets the peripheral and then jumps
// straight to the code that reads DR ("b 0x800f8a4"), so it still performs the
// read of DR, the STOP request when this is the last byte, and the store of the
// byte into the caller's buffer.
//
// DEFECT (0x0800f8e8): the byte stored after a timeout is whatever DR returns
// after the reset, which the caller cannot tell from real data, and the host
// is not told (no message, no shutdown).  The image does not show what DR
// holds after a SWRST.  The reset is the one at the end of i2c_wait()'s
// timeout path.
// Arguments: i2c is the peripheral, timeout the deadline for the RXNE wait,
// remaining the number of bytes still to read including this one (when it
// is 1, CR1 gets I2C_CR1_STOP | I2C_CR1_PE, with interrupts disabled around
// the DR read and that write).  Returns the byte read from DR.  Called from
// i2c_read().
static uint8_t
i2c_read_byte(I2C_TypeDef *i2c, uint32_t timeout, uint8_t remaining)
{
    i2c_wait(i2c, I2C_SR1_RXNE, 0, timeout);
    irqstatus_t flag = irq_save();
    uint8_t b = i2c->DR;
    if (remaining == 1)
        i2c->CR1 = I2C_CR1_STOP | I2C_CR1_PE;
    irq_restore(flag);
    return b;
}

// Stop condition.
//
// QIDI MODIFICATION (0x0800f994 - 0x0800f9ca in i2c_write): after writing
// CR1 = STOP | PE (0x201) the image waits for TXE (SR1 bit 7) to clear, as
// upstream does, and on a timeout resets the peripheral and returns instead
// of shutting down.
//
// DEFECT (0x0800f9b0): a stop that never completes is not reported to the host.
// Arguments: i2c is the peripheral, timeout the deadline for the wait.
// No return value.  Called from i2c_write().
static void
i2c_stop(I2C_TypeDef *i2c, uint32_t timeout)
{
    i2c->CR1 = I2C_CR1_STOP | I2C_CR1_PE;
    i2c_wait(i2c, 0, I2C_SR1_TXE, timeout);
}

// QIDI MODIFICATION (0x0800f924, 172 bytes).  The image checks the return
// value of i2c_start() ("bl 0x800edcc; cmp r0, #0; bne 0x800f9ac") and, when
// it is not 0, returns at once without sending any data and without a stop.
// What the host is told: the single output line "!!warnning:i2c timeout" that
// i2c_start() sent.  What it is not told: that this i2c_write failed.  The
// caller command_i2c_write (0x0800ca04) tail-calls this function
// ("b.w 0x800f924" at 0x0800ca6e) and command_i2c_modify_bits
// (0x0800cb0c) calls it at 0x0800cc24 and ignores the result; there is no
// reply message for i2c_write at all, so the host's command counts as done.
// A write_len of 0 still issues the start and the stop (0x0800f942 - 0x0800f994).
// Write write_len bytes from write to the device selected by config: start,
// send each byte, stop.  The deadline is 5000 us from the call.  No return
// value.  Called by the I2C command handlers.
void
i2c_write(struct i2c_config config, uint8_t write_len, uint8_t *write)
{
    I2C_TypeDef *i2c = config.i2c;
    uint32_t timeout = timer_read_time() + timer_from_us(5000);

    if (i2c_start(i2c, config.addr, write_len, timeout))
        return;
    while (write_len--)
        i2c_send_byte(i2c, *write++, timeout);
    i2c_stop(i2c, timeout);
}

// QIDI MODIFICATION (0x0800f7f4, 298 bytes).  Both calls of i2c_start() (the
// register write phase at 0x0800f818 and the read phase at 0x0800f874) are
// followed by "cmp r0, #0; bne 0x800f8da", and 0x0800f8da is the function's
// epilogue: on a failed start nothing more is transferred and *read is left
// untouched.  The trailing wait for RXNE to clear (0x0800f8c6 - 0x0800f8d8)
// resets the peripheral and returns on a timeout (0x0800f8fe - 0x0800f91a).
//
// DEFECT (0x0800f8da): the function has no way to tell its caller that it
// failed.  command_i2c_read (0x0800ca84) calls it at 0x0800cad2 and, without
// looking at any result, goes on to send "i2c_read_response" (0x0800cade) with
// the data buffer that i2c_read did not fill: the host receives a normal
// looking response whose content is whatever was on the MCU stack.  The only
// indication is the "!!warnning:i2c timeout" output line from i2c_start().
// command_i2c_modify_bits (0x0800cb0c) calls it at 0x0800cb8a, ignores the
// result, applies the clear/set masks to the unfilled buffer and writes that
// buffer back to the device with i2c_write at 0x0800cc24.
// Read read_len bytes into read.  When reg_len is not 0 the reg_len bytes at
// reg are written first (address phase with the write address), then a
// start with the read address (config.addr | 0x01) fetches the data.  The
// deadline is 5000 us from the call.  No return value.  Called by the I2C
// command handlers.
void
i2c_read(struct i2c_config config, uint8_t reg_len, uint8_t *reg
         , uint8_t read_len, uint8_t *read)
{
    I2C_TypeDef *i2c = config.i2c;
    uint32_t timeout = timer_read_time() + timer_from_us(5000);
    uint8_t addr = config.addr | 0x01;

    if (reg_len) {
        // write the register
        if (i2c_start(i2c, config.addr, reg_len, timeout))
            return;
        while(reg_len--)
            i2c_send_byte(i2c, *reg++, timeout);
    }
    // start/re-start and read data
    if (i2c_start(i2c, addr, read_len, timeout))
        return;
    while(read_len--) {
        *read = i2c_read_byte(i2c, timeout, read_len);
        read++;
    }
    i2c_wait(i2c, 0, I2C_SR1_RXNE, timeout);
}
#if CONFIG_QIDI_BOX_FIXES

/****************************************************************
 * Transfers that report failure (QIDI Box fixed build)
 ****************************************************************/

// Defect K (DEFECTS.md K; i2c_start 0x0800edcc with three
// attempts, r1 = 3 at 0x0800ede0; i2c_read 0x0800f7f4; i2c_write
// 0x0800f924; data stored after a timed-out wait at 0x0800f8a4): stock
// makes three start attempts against one deadline, never detects a NACK,
// stores a data byte even when its wait timed out, and returns nothing to
// the caller, so a failed transfer looks like a good one.  Fixed: one
// shared 5 ms deadline per transfer (as stock); a NACK, arbitration loss
// or bus error ends the attempt at once (stop sent, flags cleared); at
// most one immediate retry, and only after such a fast failure; nothing is
// stored for a byte that never arrived; the result is returned (0 success,
// -1 failure).  Worst-case blocking per transfer: 5 ms, plus up to about
// 11 ms for each bus clear after a deadline with a slave stretching every
// clock; up to two are allowed (before the retry after
// an arbitration loss or bus error, and after the last attempt).  Task
// context (I2C commands).

// Wait until the STOP written to
// CR1 has been generated (the peripheral clears CR1.STOP when it detects
// the stop condition), so the next CR1 write of a retry or of the next
// transfer cannot cancel it.  0 when it is done; -1 on the deadline
// (peripheral reset), so a STOP held off by a slave keeping SCL low is a
// deadline failure and gets the bus clear, not a silent success.
static int
i2c_wait_stop(I2C_TypeDef *i2c, uint32_t timeout)
{
    while (i2c->CR1 & I2C_CR1_STOP)
        if (!timer_is_before(timer_read_time(), timeout)) {
            i2c_reset(i2c);
            return -1;
        }
    return 0;
}

// Wait for SR1 bits. 0 when they arrived, -1 on the deadline (peripheral
// reset), -2 on NACK, -3 on arbitration loss or bus error;
// in both cases the stop is sent and has completed, and the
// flags are cleared (-1 when the stop itself ran into the deadline).
static int
i2c_wait_r(I2C_TypeDef *i2c, uint32_t set, uint32_t clear, uint32_t timeout)
{
    for (;;) {
        uint32_t sr1 = i2c->SR1;
        if (sr1 & (I2C_SR1_AF | I2C_SR1_ARLO | I2C_SR1_BERR)) {
            i2c->SR1 = ~(I2C_SR1_AF | I2C_SR1_ARLO | I2C_SR1_BERR) & sr1;
            i2c->CR1 = I2C_CR1_STOP | I2C_CR1_PE;
            if (i2c_wait_stop(i2c, timeout))
                return -1;
            return (sr1 & (I2C_SR1_ARLO | I2C_SR1_BERR)) ? -3 : -2;
        }
        if ((sr1 & set) == set && (sr1 & clear) == 0)
            return 0;
        if (!timer_is_before(timer_read_time(), timeout)) {
            i2c_reset(i2c);
            return -1;
        }
    }
}

// The stock i2c_start with i2c_wait_r: one attempt, no output.  0 when the
// address was acknowledged and the peripheral is master, otherwise the
// i2c_wait_r result, or -1 (peripheral reset) when MSL is clear.
static int
i2c_start_r(I2C_TypeDef *i2c, uint8_t addr, uint8_t xfer_len
            , uint32_t timeout)
{
    int ret;
    i2c->CR1 = I2C_CR1_START | I2C_CR1_PE;
    if ((ret = i2c_wait_r(i2c, I2C_SR1_SB, 0, timeout)))
        return ret;
    i2c->DR = addr;
    if (addr & 0x01)
        i2c->CR1 |= I2C_CR1_ACK;
    if ((ret = i2c_wait_r(i2c, I2C_SR1_ADDR, 0, timeout)))
        return ret;
    irqstatus_t flag = irq_save();
    uint32_t sr2 = i2c->SR2;
    if (addr & 0x01 && xfer_len == 1)
        i2c->CR1 = I2C_CR1_STOP | I2C_CR1_PE;
    irq_restore(flag);
    if (sr2 & I2C_SR2_MSL)
        return 0;
    i2c_reset(i2c);
    return -1;
}

// FW-32: once a register prefix byte has been
// handed to the device, the read is not sent again (the FW-13 write rule), so
// the results i2c_read_r retries are mapped to ones it does not: NACK -2 to
// -4, arbitration loss or bus error -3 to -1.
static int
i2c_no_replay(int ret)
{
    return ret == -2 ? -4 : ret == -3 ? -1 : ret;
}

// One attempt of a whole read transfer against the shared deadline.
static int
i2c_read_once(I2C_TypeDef *i2c, uint8_t addr, uint8_t reg_len, uint8_t *reg
              , uint8_t read_len, uint8_t *read, uint32_t timeout)
{
    int ret;
    int sent = reg_len != 0;    // reg_len is consumed below
    if (reg_len) {
        // address NACK before any byte: still retried
        if ((ret = i2c_start_r(i2c, addr, reg_len, timeout)))
            return ret;
        while (reg_len--) {
            i2c->DR = *reg++;
            if ((ret = i2c_wait_r(i2c, I2C_SR1_TXE, 0, timeout)))
                return i2c_no_replay(ret);
        }
    }
    if ((ret = i2c_start_r(i2c, addr | 0x01, read_len, timeout)))
        return sent ? i2c_no_replay(ret) : ret;
    while (read_len--) {
        if ((ret = i2c_wait_r(i2c, I2C_SR1_RXNE, 0, timeout)))
            // nothing received: store nothing
            return sent ? i2c_no_replay(ret) : ret;
        irqstatus_t flag = irq_save();
        *read++ = i2c->DR;
        if (read_len == 1)
            i2c->CR1 = I2C_CR1_STOP | I2C_CR1_PE;
        irq_restore(flag);
    }
    if ((ret = i2c_wait_r(i2c, 0, I2C_SR1_RXNE, timeout)))
        return sent ? i2c_no_replay(ret) : ret;
    ret = i2c_wait_stop(i2c, timeout);    // the STOP set above
    return sent ? i2c_no_replay(ret) : ret;
}

// Bus clear.  A slave that holds SDA low (a transfer cut
// off by the deadline in the middle of a byte, or a Box reset during a
// read) cannot be freed by the peripheral reset; it needs SCL clocks and
// then a STOP (I2C-bus specification UM10204, "bus clear").  A line is
// released by switching its pin to input (the pull-up and the slave decide
// the level, read from IDR) and pulled low by switching it to output with
// ODR 0.  MODER is switched between input, output and AF, and ODR is set to
// 0 through BSRR; OTYPER (open drain), PUPDR (pull-up) and AFR (4) keep what
// i2c_setup set, so a pin is never a push-pull output and never selects
// another alternate function.
#define I2C_CLEAR_HALF timer_from_us(5)   // half of a 100 kHz bit, as i2c_setup

// Set the MODER field of pin: 0 input, 1 output, 2 alternate function.
// The read-modify-write runs with interrupts off, so no interrupt handler
// that writes MODER of the same port can interleave with it.
static void
i2c_clear_mode(uint8_t pin, uint32_t mode)
{
    GPIO_TypeDef *regs = digital_regs[GPIO2PORT(pin)];
    uint32_t shift = (pin % 16) * 2;
    irqstatus_t flag = irq_save();
    regs->MODER = (regs->MODER & ~(3u << shift)) | (mode << shift);
    irq_restore(flag);
}

// Level of pin as read from IDR: 1 high, 0 low.
static int
i2c_clear_level(uint8_t pin)
{
    return !!(digital_regs[GPIO2PORT(pin)]->IDR & GPIO2BIT(pin));
}

// 1 when pin is an alternate-function pin with function 4
// (I2C), the state i2c_setup left it in.
static int
i2c_clear_owned(uint8_t pin)
{
    GPIO_TypeDef *regs = digital_regs[GPIO2PORT(pin)];
    uint32_t pos = pin % 16;
    return ((regs->MODER >> (pos * 2)) & 3) == 2
           && ((regs->AFR[pos / 8] >> ((pos % 8) * 4)) & 0xf) == 4;
}

static void
i2c_clear_half(void)
{
    uint32_t end = timer_read_time() + I2C_CLEAR_HALF;
    while (timer_is_before(timer_read_time(), end))
        ;
}

// Release SCL and wait (at most 1 ms) for it to read high: a slave may
// stretch the clock.  Returns 0 when it stays low.
static int
i2c_clear_scl_release(uint8_t scl)
{
    i2c_clear_mode(scl, 0);
    uint32_t end = timer_read_time() + timer_from_us(1000);
    while (!i2c_clear_level(scl))
        if (!timer_is_before(timer_read_time(), end))
            return 0;
    i2c_clear_half();
    return 1;
}

// After a transfer that ran into its deadline (i2c_wait_r has already reset
// the peripheral) or ended in an arbitration loss or bus error: if a
// slave holds SDA low, clock SCL up to 9 times until
// it lets go, send a STOP, give the pins back to the peripheral and reset
// it.  Counted as box_faults.i2c_clear.  A peripheral whose recorded pins
// are not both in the I2C alternate function is left alone and counted as
// box_faults.i2c_clear_skip.  Without clock stretching about
// 0.12 ms; at most 1 ms for the first SCL release, then 9 x (5 us + 1 ms of
// stretch + 5 us), plus the STOP.  Task context (I2C commands).
static void
i2c_bus_clear(I2C_TypeDef *i2c)
{
    const struct i2c_info *ii = box_i2c_pins[box_i2c_index(i2c)];
    if (!ii)
        return;
    uint8_t scl = ii->scl_pin, sda = ii->sda_pin;
    if (!i2c_clear_owned(scl) || !i2c_clear_owned(sda)) {
        box_faults.i2c_clear_skip++;
        return;
    }
    i2c_clear_mode(sda, 0);               // AF -> input: read the line
    if (i2c_clear_level(sda)) {
        i2c_clear_mode(sda, 2);
        return;                           // SDA free: nothing to clear
    }
    box_faults.i2c_clear++;
    i2c->CR1 = 0;                         // peripheral off
    GPIO_TypeDef *rs = digital_regs[GPIO2PORT(scl)];
    GPIO_TypeDef *rd = digital_regs[GPIO2PORT(sda)];
    rs->BSRR = GPIO2BIT(scl) << 16;       // ODR 0: "output" means low
    rd->BSRR = GPIO2BIT(sda) << 16;
    int ok = i2c_clear_scl_release(scl), i;
    for (i = 0; ok && i < 9 && !i2c_clear_level(sda); i++) {
        i2c_clear_mode(scl, 1);           // SCL low
        i2c_clear_half();
        ok = i2c_clear_scl_release(scl);  // SCL high
    }
    if (ok) {                             // STOP: SDA rises while SCL is high
        i2c_clear_mode(scl, 1);
        i2c_clear_half();
        i2c_clear_mode(sda, 1);
        i2c_clear_half();
        ok = i2c_clear_scl_release(scl);
        i2c_clear_mode(sda, 0);
        i2c_clear_half();
    }
    i2c_clear_mode(scl, 2);
    i2c_clear_mode(sda, 2);
    i2c_reset(i2c);
}

// A read of 0 bytes is refused before any bus
// activity (the read phase would never set its STOP); the caller counts it
// as an I2C failure.  After an arbitration
// loss or bus error the bus is cleared before the one retry, and a final
// -3 is cleared like a deadline.
int
i2c_read_r(struct i2c_config config, uint8_t reg_len, uint8_t *reg
           , uint8_t read_len, uint8_t *read)
{
    if (!read_len)
        return -1;
    uint32_t timeout = timer_read_time() + timer_from_us(5000);
    int ret = i2c_read_once(config.i2c, config.addr, reg_len, reg
                            , read_len, read, timeout);
    if (ret == -3)
        i2c_bus_clear(config.i2c);        // bus known bad; clear first
    if (ret == -2 || ret == -3)           // fast failure: one more attempt
        ret = i2c_read_once(config.i2c, config.addr, reg_len, reg
                            , read_len, read, timeout);
    if (ret == -1 || ret == -3)
        i2c_bus_clear(config.i2c);        // deadline hit; free the bus
    return ret ? -1 : 0;
}

// One attempt of a whole write transfer against the shared deadline: the
// bytes, each waited for with i2c_wait_r, then the stop as in the stock
// i2c_stop.
// FW-13: after the first data byte a NACK,
// arbitration loss or bus error gave -2 or -3 and the whole write was sent
// again, repeating bytes the device had already taken.  Only a failure of
// the start or address phase is retried now: in the data phase a NACK is -4
// (no retry, no bus clear: the stop has completed) and arbitration loss or
// bus error is -1 (no retry, one bus clear).
static int
i2c_write_once(I2C_TypeDef *i2c, uint8_t addr, uint8_t write_len
               , uint8_t *write, uint32_t timeout)
{
    int ret;
    if ((ret = i2c_start_r(i2c, addr, write_len, timeout)))
        return ret;
    while (write_len--) {
        i2c->DR = *write++;
        if ((ret = i2c_wait_r(i2c, I2C_SR1_TXE, 0, timeout)))
            return ret == -2 ? -4 : -1;   // FW-13: data phase
    }
    i2c->CR1 = I2C_CR1_STOP | I2C_CR1_PE;
    if ((ret = i2c_wait_r(i2c, 0, I2C_SR1_TXE, timeout)))
        return ret == -2 ? -4 : -1;       // NACK of the last byte lands here
    return i2c_wait_stop(i2c, timeout);
}

// As i2c_read_r.
int
i2c_write_r(struct i2c_config config, uint8_t write_len, uint8_t *write)
{
    uint32_t timeout = timer_read_time() + timer_from_us(5000);
    int ret = i2c_write_once(config.i2c, config.addr, write_len, write
                             , timeout);
    if (ret == -3)
        i2c_bus_clear(config.i2c);        // bus known bad; clear first
    if (ret == -2 || ret == -3)           // fast failure: one more attempt
        ret = i2c_write_once(config.i2c, config.addr, write_len, write
                             , timeout);
    if (ret == -1 || ret == -3)
        i2c_bus_clear(config.i2c);        // deadline hit; free the bus
    return ret ? -1 : 0;
}
#endif
