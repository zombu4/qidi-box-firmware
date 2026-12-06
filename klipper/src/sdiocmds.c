// Commands for sending messages on an SDIO bus
//
// Copyright (C) 2022 H. Gregor Molter <gregor.molter@secretlab.de>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy
#include "board/gpio.h" // gpio_in_setup
#include "board/sdio.h" // sdio_setup
#include "basecmd.h" // oid_alloc
#include "command.h" // DECL_COMMAND
#include "sched.h" // DECL_SHUTDOWN
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#line 13

// State of one SDIO device (config_sdio object). sdio_config: bus handle
// from sdio_setup. blocksize: bytes per data block. speed: current bus
// speed. data_buffer: 4096 byte buffer for block data read from or written
// to the card.
struct sdiodev_s {
    struct sdio_config sdio_config;
    uint32_t blocksize;
    uint32_t speed;
    uint8_t data_buffer[4096];
};

// Data transfer timeout in milliseconds; converted to bus clocks using speed.
#define TIMEOUT_MSEC 500

// Handler for "config_sdio oid=%c blocksize=%u". Allocates the device object
// and records the block size. Initial speed is set to 400000. No response.
void
command_config_sdio(uint32_t *args)
{
#if CONFIG_QIDI_BOX_FIXES
    // G6-8 (design v4 item 24): its pins (PC8-PC12, PD2) are the Box's
    // stepper, enable, dir and I2C3 pins; a host that configures SDIO is
    // refused at config time, before any print, because continuing would
    // switch those pins to the SDIO alternate function.  The command stays
    // in the dictionary, so no command id moves; every other SDIO command
    // then fails its oid lookup.
    shutdown("SDIO is not available on the QIDI Box");
#endif
#line 33
    struct sdiodev_s *sdio = oid_alloc(args[0], command_config_sdio
                                       , sizeof(*sdio));
    sdio->blocksize = args[1];
    sdio->speed = 400000; // Initial speed set to ~400khz
}
DECL_COMMAND(command_config_sdio, "config_sdio oid=%c blocksize=%u");

// Returns the sdiodev_s registered under oid by config_sdio (shuts down if
// the oid is invalid or of another type). Used by the handlers below.
struct sdiodev_s *
sdiodev_oid_lookup(uint8_t oid)
{
    return oid_lookup(oid, command_config_sdio);
}

// Handler for "sdio_set_bus oid=%c sdio_bus=%u". Selects the SDIO bus
// (args[1]) for the device. No response.
void
command_sdio_set_bus(uint32_t *args)
{
    struct sdiodev_s *sdio = sdiodev_oid_lookup(args[0]);
    sdio->sdio_config = sdio_setup(args[1]);
}
DECL_COMMAND(command_sdio_set_bus, "sdio_set_bus oid=%c sdio_bus=%u");

// Handler for "sdio_set_speed oid=%c speed=%u". Stores the speed and applies
// it to the bus. No response.
void
command_sdio_set_speed(uint32_t *args)
{
    struct sdiodev_s *sdio = sdiodev_oid_lookup(args[0]);
    sdio->speed = args[1];
    sdio_set_speed(sdio->sdio_config, sdio->speed);
}
DECL_COMMAND(command_sdio_set_speed, "sdio_set_speed oid=%c speed=%u");

// Handler for "sdio_send_command oid=%c cmd=%c argument=%u wait=%c". Sends
// one command to the card. Response: "sdio_send_command_response" with the
// error code and the raw response bytes (response_len is set by the bus
// driver).
void
command_sdio_send_command(uint32_t *args)
{
    uint8_t oid = args[0];
    uint8_t cmd = args[1];
    uint32_t argument = args[2];
    uint8_t wait = args[3];
    struct sdiodev_s *sdio = sdiodev_oid_lookup(oid);
    uint8_t response[16];
    uint8_t response_len = 0;
    uint8_t err = sdio_send_command(sdio->sdio_config, cmd, argument, wait
                                    , response, &response_len);
    sendf("sdio_send_command_response oid=%c error=%c response=%*s"
          , oid, err, response_len, response);
}
DECL_COMMAND(command_sdio_send_command
             , "sdio_send_command oid=%c cmd=%c argument=%u wait=%c");

// Handler for "sdio_read_data oid=%c cmd=%c argument=%u". Prepares a one
// block read transfer (timeout from TIMEOUT_MSEC and speed), sends the
// command and reads one block into data_buffer. Nothing is read when
// blocksize exceeds the buffer. Response: "sdio_read_data_response" with the
// error code and number of bytes read (0 on error).
void
command_sdio_read_data(uint32_t *args)
{
    uint8_t oid = args[0];
    uint8_t cmd = args[1];
    uint32_t argument = args[2];
    uint32_t data_len = 0;
    struct sdiodev_s *sdio = sdiodev_oid_lookup(oid);
#if CONFIG_QIDI_BOX_FIXES
    // G6-5 (design v4 item 24): the product in 64 bits; 500 * speed wraps
    // 32 bits above 8589934 Hz.
    uint32_t timeout = (uint64_t)TIMEOUT_MSEC * sdio->speed / 1000;
#else
#line 104
    uint32_t timeout = TIMEOUT_MSEC*sdio->speed/1000;
#endif
#line 105
    uint8_t err = sdio_prepare_data_transfer(sdio->sdio_config, 1, 1
                                             , sdio->blocksize, timeout);
    if (err == 0) {
        err = sdio_send_command(sdio->sdio_config, cmd, argument
                                , 1, NULL, NULL);
        if (err == 0) {
            data_len = sdio->blocksize;
            if (data_len <= sizeof(sdio->data_buffer)) {
                err = sdio_read_data(sdio->sdio_config, sdio->data_buffer
                                     , 1, sdio->blocksize);
            } else {
                data_len = 0;
            }
        }
    }
    sendf("sdio_read_data_response oid=%c error=%c read=%u"
          , oid, err, data_len);
}
DECL_COMMAND(command_sdio_read_data
             , "sdio_read_data oid=%c cmd=%c argument=%u");

// Handler for "sdio_write_data oid=%c cmd=%c argument=%u". Prepares a one
// block write transfer, sends the command and writes one block from
// data_buffer. Nothing is written when blocksize exceeds the buffer.
// Response: "sdio_write_data_response" with the error code and number of
// bytes written (0 on error).
void
command_sdio_write_data(uint32_t *args)
{
    uint8_t oid = args[0];
    uint8_t cmd = args[1];
    uint32_t argument = args[2];
    uint32_t data_len = 0;
    struct sdiodev_s *sdio = sdiodev_oid_lookup(oid);
#if CONFIG_QIDI_BOX_FIXES
    // G6-5 (design v4 item 24): the product in 64 bits; 500 * speed wraps
    // 32 bits above 8589934 Hz.
    uint32_t timeout = (uint64_t)TIMEOUT_MSEC * sdio->speed / 1000;
#else
#line 139
    uint32_t timeout = TIMEOUT_MSEC*sdio->speed/1000;
#endif
#line 140
    uint8_t err = sdio_prepare_data_transfer(sdio->sdio_config, 0, 1
                                             , sdio->blocksize, timeout);
    if (err == 0) {
        err = sdio_send_command(sdio->sdio_config, cmd, argument
                                , 1, NULL, NULL);
        if (err == 0) {
            data_len = sdio->blocksize;
            if (data_len <= sizeof(sdio->data_buffer)) {
                err = sdio_write_data(sdio->sdio_config, sdio->data_buffer
                                      , 1, sdio->blocksize);
            } else {
                data_len = 0;
            }
        }
    }
    sendf("sdio_write_data_response oid=%c error=%c write=%u"
          , oid, err, data_len);
}
DECL_COMMAND(command_sdio_write_data
             , "sdio_write_data oid=%c cmd=%c argument=%u");

// Handler for "sdio_read_data_buffer oid=%c offset=%u len=%c". Returns len
// bytes of data_buffer starting at offset in "sdio_read_data_buffer_response";
// len is forced to 0 if the range does not fit in the buffer.
void
command_sdio_read_data_buffer(uint32_t *args)
{
    uint8_t oid = args[0];
    uint32_t offset = args[1];
    uint8_t len = args[2];
    struct sdiodev_s *sdio = sdiodev_oid_lookup(oid);
#if CONFIG_QIDI_BOX_FIXES
    // G6-4 (design v4 item 24): offset + len wrapped 32 bits, so a huge
    // offset passed the test; the range is tested without the sum, and
    // before buf is formed.
    if (offset > sizeof(sdio->data_buffer)
        || len > sizeof(sdio->data_buffer) - offset) {
        offset = 0;
        len = 0;
    }
    uint8_t *buf = &(sdio->data_buffer[offset]);
#else
#line 171
    uint8_t *buf = &(sdio->data_buffer[offset]);

    if (offset + len > sizeof(sdio->data_buffer)) {
        len = 0;
    }
#endif
#line 176
    sendf("sdio_read_data_buffer_response oid=%c data=%*s", oid, len, buf);
}
DECL_COMMAND(command_sdio_read_data_buffer
             , "sdio_read_data_buffer oid=%c offset=%u len=%c");

// Handler for "sdio_write_data_buffer oid=%c offset=%u data=%*s". Copies the
// given bytes into data_buffer at offset; the request is ignored when it
// does not fit in the buffer. No response.
void
command_sdio_write_data_buffer(uint32_t *args)
{
    uint8_t oid = args[0];
    uint32_t offset = args[1];
    uint8_t write_data_len = args[2];
    uint8_t *write_data = command_decode_ptr(args[3]);
    struct sdiodev_s *sdio = sdiodev_oid_lookup(oid);
#if CONFIG_QIDI_BOX_FIXES
    // G6-4 (design v4 item 24): range tested without the wrapping sum.
    if (offset <= sizeof(sdio->data_buffer)
        && write_data_len <= sizeof(sdio->data_buffer) - offset)
        memcpy(&sdio->data_buffer[offset], write_data, write_data_len);
#else
#line 192
    uint8_t *buf = &(sdio->data_buffer[offset]);

    if (offset + write_data_len <= sizeof(sdio->data_buffer)) {
        memcpy(buf, write_data, write_data_len);
    }
#endif
#line 197
}
DECL_COMMAND(command_sdio_write_data_buffer
             , "sdio_write_data_buffer oid=%c offset=%u data=%*s");
