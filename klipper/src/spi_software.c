// Software SPI emulation
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/gpio.h" // gpio_out_setup
#include "basecmd.h" // oid_alloc
#include "command.h" // DECL_COMMAND
#include "sched.h" // sched_shutdown
#include "spicmds.h" // spidev_set_software_bus

// Software (bit-banged) SPI bus. miso: input pin. mosi, sclk: output pins.
// mode: SPI mode 0..3; bit 0 selects the phase (data changes before the
// first clock edge when clear) and bit 1 the idle level of the clock.
struct spi_software {
    struct gpio_in miso;
    struct gpio_out mosi, sclk;
    uint8_t mode;
};

// Handler for "spi_set_software_bus oid=%c miso_pin=%u mosi_pin=%u
// sclk_pin=%u mode=%u rate=%u". Shuts down with "Invalid spi config" if mode
// is above 3. Otherwise it sets up the three pins (miso as input with
// pull-up, mosi and sclk as outputs at 0), allocates the bus object and
// binds it to the SPI device with the given oid. The rate argument is not
// used by the code. No response.
void
command_spi_set_software_bus(uint32_t *args)
{
    uint8_t mode = args[4];
    if (mode > 3)
        shutdown("Invalid spi config");

    struct spidev_s *spi = spidev_oid_lookup(args[0]);
    struct spi_software *ss = alloc_chunk(sizeof(*ss));
    ss->miso = gpio_in_setup(args[1], 1);
    ss->mosi = gpio_out_setup(args[2], 0);
    ss->sclk = gpio_out_setup(args[3], 0);
    ss->mode = mode;
    spidev_set_software_bus(spi, ss);
}
DECL_COMMAND(command_spi_set_software_bus,
             "spi_set_software_bus oid=%c miso_pin=%u mosi_pin=%u sclk_pin=%u"
             " mode=%u rate=%u");

// Prepares the bus for a transfer by driving the clock pin to its idle level
// (bit 1 of mode).
void
spi_software_prepare(struct spi_software *ss)
{
    gpio_out_write(ss->sclk, ss->mode & 0x02);
}

// Transfers len bytes in data, most significant bit first, toggling the clock
// pin around each bit as selected by the mode (see the two branches below).
// When receive_data is non-zero, each byte in data is replaced by the byte
// read from miso; otherwise the received bytes are discarded.
void
spi_software_transfer(struct spi_software *ss, uint8_t receive_data
                      , uint8_t len, uint8_t *data)
{
    while (len--) {
        uint8_t outbuf = *data;
        uint8_t inbuf = 0;
        for (uint_fast8_t i = 0; i < 8; i++) {
            if (ss->mode & 0x01) {
                // MODE 1 & 3
                gpio_out_toggle(ss->sclk);
                gpio_out_write(ss->mosi, outbuf & 0x80);
                outbuf <<= 1;
                gpio_out_toggle(ss->sclk);
                inbuf <<= 1;
                inbuf |= gpio_in_read(ss->miso);
            } else {
                // MODE 0 & 2
                gpio_out_write(ss->mosi, outbuf & 0x80);
                outbuf <<= 1;
                gpio_out_toggle(ss->sclk);
                inbuf <<= 1;
                inbuf |= gpio_in_read(ss->miso);
                gpio_out_toggle(ss->sclk);
            }
        }

        if (receive_data)
            *data = inbuf;
        data++;
    }
}
