// Commands for sending messages on an I2C bus
//
// Copyright (C) 2018  Florian Heilmann <Florian.Heilmann@gmx.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy
#include "autoconf.h" // CONFIG_WANT_SOFTWARE_I2C
#include "basecmd.h" //oid_alloc
#include "command.h"  //sendf
#include "sched.h" //DECL_COMMAND
#include "board/gpio.h" //i2c_write/read/setup
#include "i2c_software.h" // i2c_software_setup
#include "i2ccmds.h"
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // i2c_read_r, box_fault_i2c
#endif
#line 15

// Flags kept in i2cdev_s.flags: which kind of bus the device was bound to.
enum {
    IF_SOFTWARE = 1, IF_HARDWARE = 2
};

// Handler for "config_i2c oid=%c". Allocates an i2c device object under the
// oid. The bus is bound later by i2c_set_bus or i2cdev_set_software_bus.
void
command_config_i2c(uint32_t *args)
{
    struct i2cdev_s *i2c = oid_alloc(args[0], command_config_i2c
                                     , sizeof(*i2c));
}
DECL_COMMAND(command_config_i2c, "config_i2c oid=%c");

// Returns the i2cdev_s registered under oid by config_i2c (shuts down if the
// oid is invalid or of another type). Used by other modules that own an I2C
// device.
struct i2cdev_s *
i2cdev_oid_lookup(uint8_t oid)
{
    return oid_lookup(oid, command_config_i2c);
}

// Handler for "i2c_set_bus oid=%c i2c_bus=%u rate=%u address=%u". Sets up
// the hardware I2C bus with the given rate and the low 7 bits of address and
// marks the device as hardware. No response.
void
command_i2c_set_bus(uint32_t *args)
{
    uint8_t addr = args[3] & 0x7f;
    struct i2cdev_s *i2c = i2cdev_oid_lookup(args[0]);
    i2c->i2c_config = i2c_setup(args[1], args[2], addr);
    i2c->flags |= IF_HARDWARE;
}
DECL_COMMAND(command_i2c_set_bus,
             "i2c_set_bus oid=%c i2c_bus=%u rate=%u address=%u");

// Binds the device to a software (bit-banged) I2C bus object and marks it as
// software. Called by the code that handles the software I2C configuration.
void
i2cdev_set_software_bus(struct i2cdev_s *i2c, struct i2c_software *is)
{
    i2c->i2c_software = is;
    i2c->flags |= IF_SOFTWARE;
}

// Handler for "i2c_write oid=%c data=%*s". Writes the data bytes to the
// device, through the software bus when one is bound and software I2C is
// configured, otherwise through the hardware bus. No response.
#if CONFIG_QIDI_BOX_FIXES
// Defect K (DEFECTS.md K; command_i2c_write 0x0800ca6e,
// command_i2c_read 0x0800cad2 with the sendf right after the read at
// 0x0800cade, command_i2c_modify_bits 0x0800cb8a / 0x0800cc24): stock
// ignores the transfer result and answers a failed read with stack bytes.
// Fixed: the transfer functions report failure; a failed read answers
// 0xff bytes (the AHT20 driver's CRC rejects them), a failed modify_bits
// read skips the write-back, and every failed transfer is counted
// (box_fault_i2c).  Response formats unchanged.  Task context.

// G6-7 (design v4 item 22): an oid with no bus bound yet (no i2c_set_bus
// or i2c_set_software_bus) has a zero i2c_config, whose peripheral pointer
// is NULL; such a transfer is refused as a failure before any register
// access.

// Write through whichever bus the oid uses; 0 success, -1 failure.
static int
i2cdev_write_r(struct i2cdev_s *i2c, uint8_t len, uint8_t *data)
{
    if (!(i2c->flags & (IF_SOFTWARE | IF_HARDWARE)))
        return -1;                        // G6-7: no bus bound
    if (CONFIG_WANT_SOFTWARE_I2C && i2c->flags & IF_SOFTWARE)
        return i2c_software_write_r(i2c->i2c_software, len, data);
    return i2c_write_r(i2c->i2c_config, len, data);
}

// Read through whichever bus the oid uses; 0 success, -1 failure.
static int
i2cdev_read_r(struct i2cdev_s *i2c, uint8_t reg_len, uint8_t *reg
              , uint8_t read_len, uint8_t *read)
{
    if (!(i2c->flags & (IF_SOFTWARE | IF_HARDWARE)))
        return -1;                        // G6-7: no bus bound
    if (CONFIG_WANT_SOFTWARE_I2C && i2c->flags & IF_SOFTWARE)
        return i2c_software_read_r(i2c->i2c_software, reg_len, reg
                                   , read_len, read);
    return i2c_read_r(i2c->i2c_config, reg_len, reg, read_len, read);
}

void
command_i2c_write(uint32_t *args)
{
    uint8_t oid = args[0];
    struct i2cdev_s *i2c = oid_lookup(oid, command_config_i2c);
    uint8_t data_len = args[1];
    uint8_t *data = command_decode_ptr(args[2]);
    if (i2cdev_write_r(i2c, data_len, data))
        box_fault_i2c();
}
#else
#line 66
void
command_i2c_write(uint32_t *args)
{
    uint8_t oid = args[0];
    struct i2cdev_s *i2c = oid_lookup(oid, command_config_i2c);
    uint8_t data_len = args[1];
    uint8_t *data = command_decode_ptr(args[2]);
    uint_fast8_t flags = i2c->flags;
    if (CONFIG_WANT_SOFTWARE_I2C && flags & IF_SOFTWARE)
        i2c_software_write(i2c->i2c_software, data_len, data);
    else
        i2c_write(i2c->i2c_config, data_len, data);
}
#endif
#line 79
DECL_COMMAND(command_i2c_write, "i2c_write oid=%c data=%*s");

// Handler for "i2c_read oid=%c reg=%*s read_len=%u". Sends the register
// bytes and reads read_len bytes back (software or hardware bus as above).
// Response: "i2c_read_response" with the bytes read.
void
command_i2c_read(uint32_t * args)
{
    uint8_t oid = args[0];
    struct i2cdev_s *i2c = oid_lookup(oid, command_config_i2c);
    uint8_t reg_len = args[1];
    uint8_t *reg = command_decode_ptr(args[2]);
    uint8_t data_len = args[3];
    uint8_t data[data_len];
#if CONFIG_QIDI_BOX_FIXES
    // K: a failed read answers 0xff bytes, never stack contents.
    if (i2cdev_read_r(i2c, reg_len, reg, data_len, data)) {
        memset(data, 0xff, data_len);
        box_fault_i2c();
    }
#else
#line 93
    uint_fast8_t flags = i2c->flags;
    if (CONFIG_WANT_SOFTWARE_I2C && flags & IF_SOFTWARE)
        i2c_software_read(i2c->i2c_software, reg_len, reg, data_len, data);
    else
        i2c_read(i2c->i2c_config, reg_len, reg, data_len, data);
#endif
#line 98
    sendf("i2c_read_response oid=%c response=%*s", oid, data_len, data);
}
DECL_COMMAND(command_i2c_read, "i2c_read oid=%c reg=%*s read_len=%u");

// Handler for "i2c_modify_bits oid=%c reg=%*s clear_set_bits=%*s". Reads
// the data at the register, clears the bits given in the first half of
// clear_set_bits, sets the bits given in the second half, and writes the
// result back with the register bytes in front. Shuts down with
// "i2c_modify_bits: Odd number of bits!" if the length of clear_set_bits is
// odd. No response.
void
command_i2c_modify_bits(uint32_t *args)
{
    uint8_t oid = args[0];
    struct i2cdev_s *i2c = oid_lookup(oid, command_config_i2c);
    uint8_t reg_len = args[1];
    uint8_t *reg = command_decode_ptr(args[2]);
    uint32_t clear_set_len = args[3];
    if (clear_set_len % 2 != 0)
        shutdown("i2c_modify_bits: Odd number of bits!");
    uint8_t data_len = clear_set_len/2;
    uint8_t *clear_set = command_decode_ptr(args[4]);
    uint8_t receive_data[reg_len + data_len];
#if CONFIG_QIDI_BOX_FIXES
    // K: the register is written back only when it was read; a failed read
    // or write is counted.
    memcpy(receive_data, reg, reg_len);
    if (i2cdev_read_r(i2c, reg_len, reg, data_len, receive_data + reg_len)) {
        box_fault_i2c();
        return;
    }
    for (int i = 0; i < data_len; i++) {
        receive_data[reg_len + i] &= ~clear_set[i];
        receive_data[reg_len + i] |= clear_set[data_len + i];
    }
    if (i2cdev_write_r(i2c, reg_len + data_len, receive_data))
        box_fault_i2c();
}
#else
#line 121
    uint_fast8_t flags = i2c->flags;
    memcpy(receive_data, reg, reg_len);
    if (CONFIG_WANT_SOFTWARE_I2C && flags & IF_SOFTWARE)
        i2c_software_read(
            i2c->i2c_software, reg_len, reg, data_len, receive_data + reg_len);
    else
        i2c_read(
            i2c->i2c_config, reg_len, reg, data_len, receive_data + reg_len);
    for (int i = 0; i < data_len; i++) {
        receive_data[reg_len + i] &= ~clear_set[i];
        receive_data[reg_len + i] |= clear_set[data_len + i];
    }
    if (CONFIG_WANT_SOFTWARE_I2C && flags & IF_SOFTWARE)
        i2c_software_write(i2c->i2c_software, reg_len + data_len, receive_data);
    else
        i2c_write(i2c->i2c_config, reg_len + data_len, receive_data);
}
#endif
#line 138
DECL_COMMAND(command_i2c_modify_bits,
             "i2c_modify_bits oid=%c reg=%*s clear_set_bits=%*s");
