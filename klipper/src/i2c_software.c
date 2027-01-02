// Software I2C emulation
//
// Copyright (C) 2023  Kevin O'Connor <kevin@koconnor.net>
// Copyright (C) 2023  Alan.Ma <tech@biqu3d.com>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy
#include "board/gpio.h" // gpio_out_setup
#include "board/internal.h" // gpio_peripheral
#include "board/misc.h" // timer_read_time
#include "basecmd.h" // oid_alloc
#include "command.h" // DECL_COMMAND
#include "sched.h" // sched_shutdown
#include "i2ccmds.h" // i2cdev_set_software_bus
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // i2c_software_read_r, box_faults
#endif
#line 16

// Software (bit-banged) I2C bus. scl_out, sda_out: pins driven low or
// released; scl_in, sda_in: the same pins read as inputs. addr: device
// address already shifted left by one (bit 0 is the read/write bit).
// ticks: half bit time in ns; i2c_delay converts it to timer ticks.
struct i2c_software {
    struct gpio_out scl_out, sda_out;
    struct gpio_in scl_in, sda_in;
    uint8_t addr;
    unsigned int ticks;             // nanoseconds, not ticks
};

// Handler for "i2c_set_software_bus oid=%c scl_pin=%u sda_pin=%u rate=%u
// address=%u". Allocates the bus object, sets the half bit time (5000, see
// i2c_delay) and the shifted 7 bit address, sets up the two pins as inputs
// and outputs, and binds the bus to the I2C device with the given oid. The
// rate argument is not used by the code. No response.
void
command_i2c_set_software_bus(uint32_t *args)
{
    struct i2cdev_s *i2c = i2cdev_oid_lookup(args[0]);
    struct i2c_software *is = alloc_chunk(sizeof(*is));
    is->ticks = 1000000 / 100 / 2; // 100KHz
    is->addr = (args[4] & 0x7f) << 1; // address format shifted
#if CONFIG_QIDI_BOX_FIXES
    // FW-22: both lines start released (input, pull-up), so a slave holding
    // one low is not driven high against it.  The output handles are only
    // ever used with gpio_out_reset(..., 0), which drives low.
    is->scl_in = gpio_in_setup(args[1], 1);
    is->scl_out = (struct gpio_out){ .regs = is->scl_in.regs
                                     , .bit = is->scl_in.bit };
    is->sda_in = gpio_in_setup(args[2], 1);
    is->sda_out = (struct gpio_out){ .regs = is->sda_in.regs
                                     , .bit = is->sda_in.bit };
#else
#line 40
    is->scl_in = gpio_in_setup(args[1], 1);
    is->scl_out = gpio_out_setup(args[1], 1);
    is->sda_in = gpio_in_setup(args[2], 1);
    is->sda_out = gpio_out_setup(args[2], 1);
#endif
#line 44
    i2cdev_set_software_bus(i2c, is);
}
DECL_COMMAND(command_i2c_set_software_bus,
             "i2c_set_software_bus oid=%c scl_pin=%u sda_pin=%u"
             " rate=%u address=%u");

// Delay between line changes: see below.
// The AVR micro-controllers require specialized timing
#if CONFIG_MACH_AVR

#define i2c_delay(ticks) (void)(ticks)

#else

// Converts a duration in nanoseconds to timer ticks.
static unsigned int
nsecs_to_ticks(uint32_t ns)
{
    return timer_from_us(ns * 1000) / 1000000;
}

// Busy-waits for the given number of nanoseconds (converted to timer ticks).
static void
i2c_delay(unsigned int ticks) {
    unsigned int t = timer_read_time() + nsecs_to_ticks(ticks);
#if CONFIG_QIDI_BOX_FIXES
    // The plain compare is not wrap-safe: with t
    // past the 2^32 wrap it ends at once (a short half bit), and with the
    // clock just below the wrap it spins until the clock comes round again,
    // 51 s, which the watchdog ends in a reset.  timer_is_before compares
    // the signed difference, as every other wait in the firmware does.
    while (timer_is_before(timer_read_time(), t))
        ;
#else
#line 69
    while (t > timer_read_time());
#endif
#line 70
}

#endif

// Sends the ack bit: releases SDA (NACK) when ack is non-zero, pulls it low
// (ACK) when zero; the caller's remaining == 0 NACKs the last byte.
static void
i2c_software_send_ack(struct i2c_software *is, const uint8_t ack)
{
    if (ack) {
        gpio_in_reset(is->sda_in, 1);
    } else {
        gpio_out_reset(is->sda_out, 0);
    }
    i2c_delay(is->ticks);
    gpio_in_reset(is->scl_in, 1);
    i2c_delay(is->ticks);
    gpio_out_reset(is->scl_out, 0);
}

// Reads the ack bit sent by the device: releases SDA, pulses SCL, samples
// SDA and returns it (non-zero means no ack). Leaves SCL low and SDA
// released.
static uint8_t
i2c_software_read_ack(struct i2c_software *is)
{
    uint8_t nack = 0;
    gpio_in_reset(is->sda_in, 1);
    i2c_delay(is->ticks);
    gpio_in_reset(is->scl_in, 1);
    nack = gpio_in_read(is->sda_in);
    i2c_delay(is->ticks);
    gpio_out_reset(is->scl_out, 0);
    gpio_in_reset(is->sda_in, 1);
    return nack;
}

// Sends one byte, most significant bit first, clocking each bit with SCL,
// then reads the ack bit. A missing ack sends the output message
// "!!warnning:%s" with "soft_i2c NACK" and does not stop the transfer (see
// the notes below).
static void
i2c_software_send_byte(struct i2c_software *is, uint8_t b)
{
    for (uint_fast8_t i = 0; i < 8; i++) {
        if (b & 0x80) {
            gpio_in_reset(is->sda_in, 1);
        } else {
            gpio_out_reset(is->sda_out, 0);
        }
        b <<= 1;
        i2c_delay(is->ticks);
        gpio_in_reset(is->scl_in, 1);
        i2c_delay(is->ticks);
        gpio_out_reset(is->scl_out, 0);
    }

    // QIDI MODIFICATION, recovered from the Box image at 0x0800e23c.
    // Upstream is:
    //
    //     if (i2c_software_read_ack(is)) {
    //         shutdown("soft_i2c NACK");
    //     }
    //
    // The ACK bit is not discarded in this firmware: i2c_software_read_ack()
    // is inlined (0x0800e0fe - 0x0800e1be: SDA released, SCL released, SDA
    // sampled with "ldr r4, [r2, #16]" (GPIOx_IDR) and "ands r4, r4, r3" with
    // the pin mask, SCL driven low, SDA released again) and the result is
    // tested at the very end of the function:
    //
    //   0800e1d2  cbnz r4, 0x800e238     ; NACK -> report
    //   0800e1d4  ldmia.w sp!, {r3-r9, sl, fp, pc}   ; ACK -> return
    //   0800e238  ldmia.w sp!, {r3-r9, sl, fp, lr}
    //   0800e23c  ldr  r1, [pc, #92]     ; 0x080111e0 = "soft_i2c NACK"
    //   0800e23e  ldr  r0, [pc, #96]     ; 0x080103b8 = encoder, msg id 134,
    //                                    ;   one PT_string parameter
    //   0800e240  b.w  0x80083a4         ; tail call command_sendf
    //
    // Message id 134 is the output "!!warnning:%s" of the firmware's own
    // dictionary (QIDI's text, upstream has no such message).  So a NACK
    // sends "!!warnning:soft_i2c NACK" to the host and the function returns;
    // there is no shutdown.  "soft_i2c NACK" is accordingly not among the 47
    // static_string_id shutdown strings of the dictionary.  Unlike the
    // overflow case in move_alloc(), the interrupt mask has already been
    // restored here (msr PRIMASK, r5 at 0x0800e1ce).
    //
    // DEFECT (0x0800e1d2, 0x0800e240): a NACK from the I2C device no longer
    // stops the MCU.  The write or read sequence carries on with the next
    // byte and the final stop condition, so the host gets one warning line
    // and nothing else: no shutdown, no error return to the caller (this
    // function and its callers return void, so the device-level command is
    // never marked as failed).  The transfer is silently lost on the device
    // while the host's command is treated as done.
    if (i2c_software_read_ack(is)) {
        output("!!warnning:%s", "soft_i2c NACK");
    }
}

// Reads one byte, most significant bit first, then sends an ack (more bytes
// to read, remaining != 0) or no ack (last byte, remaining == 0).
static uint8_t
i2c_software_read_byte(struct i2c_software *is, uint8_t remaining)
{
    uint8_t b = 0;
    gpio_in_reset(is->sda_in, 1);
    for (uint_fast8_t i = 0; i < 8; i++) {
        i2c_delay(is->ticks);
        gpio_in_reset(is->scl_in, 1);
        i2c_delay(is->ticks);
        b <<= 1;
        b |= gpio_in_read(is->sda_in);
        gpio_out_reset(is->scl_out, 0);
    }
    gpio_in_reset(is->sda_in, 1);
    i2c_software_send_ack(is, remaining == 0);
    return b;
}

// Generates a start condition and sends the address byte addr.
static void
i2c_software_start(struct i2c_software *is, uint8_t addr)
{
    i2c_delay(is->ticks);
    gpio_in_reset(is->sda_in, 1);
    gpio_in_reset(is->scl_in, 1);
    i2c_delay(is->ticks);
    gpio_out_reset(is->sda_out, 0);
    i2c_delay(is->ticks);
    gpio_out_reset(is->scl_out, 0);

    i2c_software_send_byte(is, addr);
}

// Generates a stop condition.
static void
i2c_software_stop(struct i2c_software *is)
{
    gpio_out_reset(is->sda_out, 0);
    i2c_delay(is->ticks);
    gpio_in_reset(is->scl_in, 1);
    i2c_delay(is->ticks);
    gpio_in_reset(is->sda_in, 1);
}

// Writes write_len bytes to the device: start with the write address, each
// byte, stop. Used by the i2c_write and i2c_modify_bits commands.
void
i2c_software_write(struct i2c_software *is, uint8_t write_len, uint8_t *write)
{
    i2c_software_start(is, is->addr);
    while (write_len--)
        i2c_software_send_byte(is, *write++);
    i2c_software_stop(is);
}

// Reads read_len bytes into read. If reg_len is non-zero it first writes the
// reg_len register bytes, then starts again with the read address, reads the
// bytes (last one with no ack) and stops. Used by the i2c_read and
// i2c_modify_bits commands.
void
i2c_software_read(struct i2c_software *is, uint8_t reg_len, uint8_t *reg
                  , uint8_t read_len, uint8_t *read)
{
    uint8_t addr = is->addr | 0x01;

    if (reg_len) {
        // write the register
        i2c_software_start(is, is->addr);
        while(reg_len--)
            i2c_software_send_byte(is, *reg++);
    }
    // start/re-start and read data
    i2c_software_start(is, addr);
    while(read_len--) {
        *read = i2c_software_read_byte(is, read_len);
        read++;
    }
    i2c_software_stop(is);
}
#if CONFIG_QIDI_BOX_FIXES

/****************************************************************
 * Transfers that report failure (QIDI Box fixed build)
 ****************************************************************/

// Defect K/J (DEFECTS.md J and K; i2c_software_send_byte,
// image 0x0800e064: the ACK bit is sampled at 0x0800e178 and tested at
// 0x0800e1d2, but a NACK only prints "!!warnning:soft_i2c NACK" and the
// transfer carries on).  Fixed: a NACK ends the attempt at once with a
// stop; at most one immediate retry; the result is returned (0 success,
// -1 failure) and counted by i2ccmds.c instead of printed.  The bit timing
// is the stock one.  Task context (I2C commands).
// FW-13: a write is retried only after an
// address NACK, never once a data byte has been sent.

// The stock byte loop, returning the NACK bit instead of printing it.
static uint8_t
i2c_software_send_byte_r(struct i2c_software *is, uint8_t b)
{
    for (uint_fast8_t i = 0; i < 8; i++) {
        if (b & 0x80) {
            gpio_in_reset(is->sda_in, 1);
        } else {
            gpio_out_reset(is->sda_out, 0);
        }
        b <<= 1;
        i2c_delay(is->ticks);
        gpio_in_reset(is->scl_in, 1);
        i2c_delay(is->ticks);
        gpio_out_reset(is->scl_out, 0);
    }
    return i2c_software_read_ack(is);
}

// The stock start condition, then the address byte; returns its NACK bit
// (0 or 1), or 2 when SDA is held low.
// With both lines
// released, an SDA that reads low means a slave holds the bus; the stock
// code would go on and read that low level as an ACK of every byte.  It is
// counted as box_faults.i2c_sda_low, reported as sda=.  It
// has its own result (2), so the caller fails the transfer
// without the retry a NACK gets (a held bus does not free itself within
// one retry) and the event is counted once per transfer.
static uint8_t
i2c_software_start_r(struct i2c_software *is, uint8_t addr)
{
    i2c_delay(is->ticks);
    gpio_in_reset(is->sda_in, 1);
    gpio_in_reset(is->scl_in, 1);
    i2c_delay(is->ticks);
    if (!gpio_in_read(is->sda_in)) {
        box_faults.i2c_sda_low++;
        return 2;
    }
    gpio_out_reset(is->sda_out, 0);
    i2c_delay(is->ticks);
    gpio_out_reset(is->scl_out, 0);

    return i2c_software_send_byte_r(is, addr);
}

// One write attempt: 0, -2 after an address NACK, -3 when SDA was held low,
// -4 after a data NACK; the stop is sent in every case.
// FW-13: a data NACK gave -2 and the whole
// write was sent again, repeating bytes the device had already taken; it now
// has its own result, which is not retried.
static int
i2c_software_write_once(struct i2c_software *is, uint8_t write_len
                        , uint8_t *write)
{
    int ret = 0;
    uint8_t st = i2c_software_start_r(is, is->addr);
    if (st)
        ret = st == 2 ? -3 : -2;
    while (!ret && write_len--)
        if (i2c_software_send_byte_r(is, *write++))
            ret = -4;       // data NACK: bytes already sent, no retry
    i2c_software_stop(is);
    return ret;
}

int
i2c_software_write_r(struct i2c_software *is, uint8_t write_len
                     , uint8_t *write)
{
    int ret = i2c_software_write_once(is, write_len, write);
    if (ret == -2)                // address NACK: one more attempt
        ret = i2c_software_write_once(is, write_len, write);
    return ret ? -1 : 0;
}

// One read attempt: 0, -2 after a NACK, -3 when SDA was held low;
// the stop is sent in every case and nothing is stored on a failure.
// FW-32: a NACK after a register prefix byte
// was sent gives -4, which is not retried (the FW-13 write rule), so the
// device does not take the prefix twice.
static int
i2c_software_read_once(struct i2c_software *is, uint8_t reg_len, uint8_t *reg
                       , uint8_t read_len, uint8_t *read)
{
    uint8_t st = 0;
    uint8_t sent = 0;       // a prefix byte has been sent
    if (reg_len) {
        if ((st = i2c_software_start_r(is, is->addr)))
            goto fail;
        while (reg_len--) {
            sent = 1;
            if (i2c_software_send_byte_r(is, *reg++))
                goto nack;
        }
    }
    if ((st = i2c_software_start_r(is, is->addr | 0x01)))
        goto fail;
    while (read_len--) {
        *read = i2c_software_read_byte(is, read_len);
        read++;
    }
    i2c_software_stop(is);
    return 0;
fail:
    if (st == 2) {
        i2c_software_stop(is);
        return -3;
    }
nack:
    i2c_software_stop(is);
    return sent ? -4 : -2;
}

int
i2c_software_read_r(struct i2c_software *is, uint8_t reg_len, uint8_t *reg
                    , uint8_t read_len, uint8_t *read)
{
    int ret = i2c_software_read_once(is, reg_len, reg, read_len, read);
    if (ret == -2)                        // NACK: one more attempt
        ret = i2c_software_read_once(is, reg_len, reg, read_len, read);
    return ret ? -1 : 0;
}
#endif
