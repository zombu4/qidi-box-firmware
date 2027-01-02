// SPI functions on STM32
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/io.h" // readb, writeb
#include "command.h" // shutdown
#include "gpio.h" // spi_setup
#include "internal.h" // gpio_peripheral
#include "sched.h" // sched_shutdown
#if CONFIG_QIDI_BOX_FIXES
#include "board/irq.h" // irq_save
#include "board/misc.h" // timer_read_time
#include "qidi/box_fixes.h" // box_faults
#endif
#line 12

// Description of one selectable SPI bus: the peripheral block, the MISO,
// MOSI and SCK pins and the alternate function number of each pin.
struct spi_info {
    SPI_TypeDef *spi;
    uint8_t miso_pin, mosi_pin, sck_pin, miso_af, mosi_af, sck_af;
};

// Bus names the host may select; each enumeration value is the index into
// spi_bus[] below and BUS_PINS_* lists the pins as MISO,MOSI,SCK.  Which
// extra buses exist depends on the CONFIG_MACH_* options and on whether
// SPI3, SPI4 or GPIOI are defined by the chip header.
DECL_ENUMERATION("spi_bus", "spi2", 0);
DECL_CONSTANT_STR("BUS_PINS_spi2", "PB14,PB15,PB13");
DECL_ENUMERATION("spi_bus", "spi1", 1);
DECL_CONSTANT_STR("BUS_PINS_spi1", "PA6,PA7,PA5");
DECL_ENUMERATION("spi_bus", "spi1a", 2);
DECL_CONSTANT_STR("BUS_PINS_spi1a", "PB4,PB5,PB3");

#if CONFIG_MACH_STM32G4
 DECL_ENUMERATION("spi_bus", "spi2_PA10_PA11_PF1", 3);
 DECL_CONSTANT_STR("BUS_PINS_spi2_PA10_PA11_PF1", "PA10,PA11,PF1");
#elif !CONFIG_MACH_STM32F1
 DECL_ENUMERATION("spi_bus", "spi2a", 3);
 DECL_CONSTANT_STR("BUS_PINS_spi2a", "PC2,PC3,PB10");
#endif
#ifdef SPI3
 DECL_ENUMERATION("spi_bus", "spi3", 4);
 DECL_CONSTANT_STR("BUS_PINS_spi3", "PB4,PB5,PB3");
 #if CONFIG_MACH_STM32F4 || CONFIG_MACH_STM32G4
  DECL_ENUMERATION("spi_bus", "spi3a", 5);
  DECL_CONSTANT_STR("BUS_PINS_spi3a", "PC11,PC12,PC10");
  #ifdef SPI4
   DECL_ENUMERATION("spi_bus", "spi4", 6);
   DECL_CONSTANT_STR("BUS_PINS_spi4", "PE13,PE14,PE12");
  #elif defined(GPIOI)
   DECL_ENUMERATION("spi_bus", "spi2b", 6);
   DECL_CONSTANT_STR("BUS_PINS_spi2b", "PI2,PI3,PI1");
  #endif
 #endif
 #if CONFIG_MACH_STM32G0B1
    DECL_ENUMERATION("spi_bus", "spi2_PB2_PB11_PB10", 5);
    DECL_CONSTANT_STR("BUS_PINS_spi2_PB2_PB11_PB10", "PB2,PB11,PB10");
#endif
#endif

// GPIO_FUNCTION_ALL(fn) expands to the same alternate function for MISO,
// MOSI and SCK.  SPI_FUNCTION_ALL is function 0 on F0/G0 and 5 otherwise.
#define GPIO_FUNCTION_ALL(fn) GPIO_FUNCTION(fn), \
    GPIO_FUNCTION(fn), GPIO_FUNCTION(fn)

#if CONFIG_MACH_STM32F0 || CONFIG_MACH_STM32G0
 #define SPI_FUNCTION_ALL GPIO_FUNCTION_ALL(0)
#else
 #define SPI_FUNCTION_ALL GPIO_FUNCTION_ALL(5)
#endif

// Table of buses in the same order as the enumeration values above.
static const struct spi_info spi_bus[] = {
    { SPI2, GPIO('B', 14), GPIO('B', 15), GPIO('B', 13), SPI_FUNCTION_ALL },
    { SPI1, GPIO('A', 6), GPIO('A', 7), GPIO('A', 5), SPI_FUNCTION_ALL },
    { SPI1, GPIO('B', 4), GPIO('B', 5), GPIO('B', 3), SPI_FUNCTION_ALL },
#if CONFIG_MACH_STM32G4
    { SPI2, GPIO('A', 10), GPIO('A', 11), GPIO('F', 1), SPI_FUNCTION_ALL },
#else
    { SPI2, GPIO('C', 2), GPIO('C', 3), GPIO('B', 10), SPI_FUNCTION_ALL },
#endif
#ifdef SPI3
    { SPI3, GPIO('B', 4), GPIO('B', 5), GPIO('B', 3), GPIO_FUNCTION_ALL(6) },
 #if CONFIG_MACH_STM32F4 || CONFIG_MACH_STM32G4
    { SPI3, GPIO('C', 11), GPIO('C', 12), GPIO('C', 10), GPIO_FUNCTION_ALL(6) },
  #ifdef SPI4
    { SPI4, GPIO('E', 13), GPIO('E', 14), GPIO('E', 12), GPIO_FUNCTION_ALL(5) },
  #elif defined(GPIOI)
    { SPI2, GPIO('I', 2), GPIO('I', 3), GPIO('I', 1), GPIO_FUNCTION_ALL(5) },
  #endif
 #endif
 #if CONFIG_MACH_STM32G0B1
    { SPI2, GPIO('B', 2), GPIO('B', 11), GPIO('B', 10),
        GPIO_FUNCTION(1), GPIO_FUNCTION(0), GPIO_FUNCTION(5) },
 #endif
#endif
};

// Prepare an SPI bus.  Arguments: bus an index into spi_bus[] (out of range
// calls shutdown("Invalid spi bus")), mode the SPI mode placed at
// SPI_CR1_CPHA_Pos, rate the wanted clock in Hz.  If the peripheral clock is
// off it enables it, sets MISO (pull-up), MOSI and SCK to their alternate
// functions and, on F0/F7/G0/G4/L4, writes CR2 (SPI_CR2_FRXTH, data size
// 7 in SPI_CR2_DS).  The baud divider is the smallest of 0..7 for which the
// peripheral clock shifted right by div + 1 does not exceed rate.  Returns an
// spi_config whose spi_cr1 is the CR1 value (SPE, MSTR, SSM, SSI, mode and
// divider); CR1 itself is written later by spi_prepare().
struct spi_config
spi_setup(uint32_t bus, uint8_t mode, uint32_t rate)
{
    if (bus >= ARRAY_SIZE(spi_bus))
        shutdown("Invalid spi bus");

    // Enable SPI
    SPI_TypeDef *spi = spi_bus[bus].spi;
    if (!is_enabled_pclock((uint32_t)spi)) {
        enable_pclock((uint32_t)spi);
        gpio_peripheral(spi_bus[bus].miso_pin, spi_bus[bus].miso_af, 1);
        gpio_peripheral(spi_bus[bus].mosi_pin, spi_bus[bus].mosi_af, 0);
        gpio_peripheral(spi_bus[bus].sck_pin, spi_bus[bus].sck_af, 0);

        // Configure CR2 on stm32 f0/f7/g0/l4/g4
#if CONFIG_MACH_STM32F0 || CONFIG_MACH_STM32F7 || \
    CONFIG_MACH_STM32G0 || CONFIG_MACH_STM32G4 || \
    CONFIG_MACH_STM32L4
        spi->CR2 = SPI_CR2_FRXTH | (7 << SPI_CR2_DS_Pos);
#endif
    }

    // Calculate CR1 register
    uint32_t pclk = get_pclock_frequency((uint32_t)spi);
    uint32_t div = 0;
    while ((pclk >> (div + 1)) > rate && div < 7)
        div++;
    uint32_t cr1 = ((mode << SPI_CR1_CPHA_Pos) | (div << SPI_CR1_BR_Pos)
                    | SPI_CR1_SPE | SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI);

    return (struct spi_config){ .spi = spi, .spi_cr1 = cr1 };
}

// Make CR1 match config.spi_cr1 before a transfer.  If it already does
// nothing is done.  Otherwise SPE is cleared first, the write is flushed by
// reading CR1 back, then the new value is written.
void
spi_prepare(struct spi_config config)
{
    SPI_TypeDef *spi = config.spi;
    uint32_t cr1 = spi->CR1;
    if (cr1 == config.spi_cr1)
        return;
    // The SPE bit must be disabled before changing CPOL/CPHA bits
    spi->CR1 = cr1 & ~SPI_CR1_SPE;
    spi->CR1; // Force flush of previous write
    spi->CR1 = config.spi_cr1;
}

#if CONFIG_QIDI_BOX_FIXES
// FW-21: both status waits of the stock transfer had no end, so a stuck SPI
// peripheral held the caller until the watchdog reset the Box.

// Longest wait for one status flag.  The slowest byte at the largest divider
// takes about 49 us.
#define SPI_WAIT_TICKS timer_from_us(200)

// Wait until (SR & mask) == want: 0, or -1 when the limit ran out.  SR is read
// once more after the limit, so an interrupt that ran during the wait cannot
// make a finished byte look stuck.
static int
spi_wait(SPI_TypeDef *spi, uint32_t mask, uint32_t want)
{
    uint32_t end = timer_read_time() + SPI_WAIT_TICKS;
    while ((spi->SR & mask) != want)
        if (!timer_is_before(timer_read_time(), end))
            return (spi->SR & mask) == want ? 0 : -1;
    return 0;
}

// Pulse the peripheral's RCC reset bit, so the next transfer starts from
// reset: spi_prepare finds CR1 differing and writes it again (spi_setup
// writes no CR2 on this chip).
static void
spi_reset(SPI_TypeDef *spi)
{
    struct cline cl = lookup_clock_line((uint32_t)spi);
    if (!cl.rst)
        return;
    irqstatus_t flag = irq_save();
    *cl.rst |= cl.bit;
    *cl.rst &= ~cl.bit;
    *cl.rst;
    irq_restore(flag);
}

// As the stock transfer, with both waits bounded.  DR then SR are read first,
// which drops a late byte and an overrun left behind.  On a timeout the
// transfer is abandoned: the peripheral is reset, the bytes not received are
// returned as 0xff and box_faults.spi_fail counts it.
void
spi_transfer(struct spi_config config, uint8_t receive_data,
             uint8_t len, uint8_t *data)
{
    SPI_TypeDef *spi = config.spi;
    (void)spi->DR;
    (void)spi->SR;
    while (len) {
        writeb((void*)&spi->DR, *data);
        if (spi_wait(spi, SPI_SR_RXNE, SPI_SR_RXNE))
            goto fail;
        uint8_t rdata = readb((void*)&spi->DR);
        if (receive_data)
            *data = rdata;
        data++;
        len--;
    }
    // Wait for any remaining SCLK updates before returning
    if (spi_wait(spi, SPI_SR_TXE|SPI_SR_BSY, SPI_SR_TXE))
        goto fail;
    return;
fail:
    spi_reset(spi);
    box_faults.spi_fail++;
    if (receive_data)
        while (len--)
            *data++ = 0xff;
}
#else
#line 154
// Send len bytes from data.  Argument receive_data non-zero stores each
// received byte back into data, zero discards it.  Each byte is written to
// DR, the function waits for RXNE and reads DR; at the end it waits until
// TXE is set and BSY is clear so all clock cycles are done.
void
spi_transfer(struct spi_config config, uint8_t receive_data,
             uint8_t len, uint8_t *data)
{
    SPI_TypeDef *spi = config.spi;
    while (len--) {
        writeb((void*)&spi->DR, *data);
        while (!(spi->SR & SPI_SR_RXNE))
            ;
        uint8_t rdata = readb((void*)&spi->DR);
        if (receive_data)
            *data = rdata;
        data++;
    }
    // Wait for any remaining SCLK updates before returning
    while ((spi->SR & (SPI_SR_TXE|SPI_SR_BSY)) != SPI_SR_TXE)
        ;
}
#endif
