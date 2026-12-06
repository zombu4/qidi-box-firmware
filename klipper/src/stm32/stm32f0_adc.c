// ADC functions on STM32
//
// Copyright (C) 2019-2020  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/irq.h" // irq_save
#include "board/misc.h" // timer_from_us
#include "command.h" // shutdown
#include "compiler.h" // ARRAY_SIZE
#include "generic/armcm_timer.h" // udelay
#include "gpio.h" // gpio_adc_setup
#include "internal.h" // GPIO
#include "sched.h" // sched_shutdown

// Largest raw reading of the 12 bit ADC; exported to the host as ADC_MAX.
DECL_CONSTANT("ADC_MAX", 4095);

// Pseudo pin number (not a real GPIO) that selects the internal
// temperature sensor channel.
#define ADC_TEMPERATURE_PIN 0xfe
// Make the pin name ADC_TEMPERATURE known to the host configuration.
DECL_ENUMERATION("pin", "ADC_TEMPERATURE", ADC_TEMPERATURE_PIN);

// Table of ADC input pins. The index of a pin in this table is its ADC
// channel number; gpio_adc_setup() turns it into the bit mask 1 << index
// that is later written to ADC CHSELR.
static const uint8_t adc_pins[] = {
    GPIO('A', 0), GPIO('A', 1), GPIO('A', 2), GPIO('A', 3),
    GPIO('A', 4), GPIO('A', 5), GPIO('A', 6), GPIO('A', 7),
    GPIO('B', 0), GPIO('B', 1),
// stm32f0: channels 0-7 are PA0-PA7, 8-9 are PB0-PB1, then PC0-PC5 and
// the temperature sensor.
#if CONFIG_MACH_STM32F0
    GPIO('C', 0), GPIO('C', 1),
    GPIO('C', 2), GPIO('C', 3), GPIO('C', 4), GPIO('C', 5),
    ADC_TEMPERATURE_PIN
// stm32g0: PB2 and PB10 follow PB1, then the temperature sensor, two
// entries of 0x00 (no pin) that fill unused channel slots, and finally
// PB11, PB12, PC4 and PC5.
#elif CONFIG_MACH_STM32G0
    GPIO('B', 2), GPIO('B', 10),
    ADC_TEMPERATURE_PIN, 0x00, 0x00,
    GPIO('B', 11), GPIO('B', 12), GPIO('C', 4), GPIO('C', 5),
#endif
};

// This function configures the stm32f0 variant only. It defines CR_FLAGS
// (extra bits OR-ed into every ADC CR write) as 0 and sets the sample
// time in ADC1 SMPR. Called from gpio_adc_setup() on first use of ADC1;
// the body is compiled only when CONFIG_MACH_STM32F0 is set.
// Setup and calibrate ADC on stm32f0 chips
static void
stm32f0_adc_setup(void)
{
#if CONFIG_MACH_STM32F0
    #define CR_FLAGS 0
    ADC_TypeDef *adc = ADC1;
    // SMPR field SMP is written with the value 4 (the existing note gives
    // the resulting sample time).
    // 100: 41.5 ADC clock cycles
    adc->SMPR = 4 << ADC_SMPR_SMP_Pos;
#endif
}

// This function configures the stm32g0 variant only. It defines CR_FLAGS
// as ADC_CR_ADVREGEN so every ADC CR write keeps the voltage regulator
// enabled, sets the sample time and clock mode, and waits for the
// regulator. Called from gpio_adc_setup() on first use of ADC1; the body
// is compiled only when CONFIG_MACH_STM32G0 is set.
// Setup and calibrate ADC on stm32g0 chips
static void
stm32g0_adc_setup(void)
{
#if CONFIG_MACH_STM32G0
    #define CR_FLAGS ADC_CR_ADVREGEN
    ADC_TypeDef *adc = ADC1;
    // SMPR field SMP1 is written with the value 5 (the existing note gives
    // the resulting sample time).
    // 101: 39.5 ADC clock cycles
    adc->SMPR = 5 << ADC_SMPR_SMP1_Pos;
    // CFGR2 field CKMODE is set to 2 (clock selection noted in the trailing
    // comment).
    adc->CFGR2 = 2 << ADC_CFGR2_CKMODE_Pos; // 16Mhz

    // The existing note below refers to the CR write and the wait that
    // follow.
    // Enable voltage regulator
    adc->CR = CR_FLAGS;
    // Busy-wait 20 microseconds using the system timer so the regulator can
    // start before calibration.
    uint32_t end = timer_read_time() + timer_from_us(20);
    while (timer_is_before(timer_read_time(), end))
        ;
#endif
}

// Set up an ADC input. Argument: pin, a GPIO() number or
// ADC_TEMPERATURE_PIN. Returns a struct gpio_adc holding the channel mask
// (1 << table index). Called through the generic gpio_adc_setup() API
// from the analog input code. Calls shutdown() if the pin is not in
// adc_pins[]. Side effects: on the first call enables the ADC1 clock,
// calibrates and enables ADC1; then routes the pin to analog mode (or
// enables the temperature sensor).
struct gpio_adc
gpio_adc_setup(uint32_t pin)
{
    // Find pin in adc_pins table
    int chan;
    for (chan=0; ; chan++) {
        if (chan >= ARRAY_SIZE(adc_pins))
            shutdown("Not a valid ADC pin");
        if (adc_pins[chan] == pin)
            break;
    }

    // Done only once: when the ADC1 clock is not yet enabled.
    // Enable the ADC
    if (!is_enabled_pclock(ADC1_BASE)) {
        enable_pclock(ADC1_BASE);
        if (CONFIG_MACH_STM32F0)
            stm32f0_adc_setup();
        else if (CONFIG_MACH_STM32G0)
            stm32g0_adc_setup();

        // Calibration: ADCAL is set in CR and the loop waits until hardware
        // clears it.
        // Start calibration and wait for completion
        ADC_TypeDef *adc = ADC1;
        adc->CR = CR_FLAGS | ADC_CR_ADCAL;
        while (adc->CR & ADC_CR_ADCAL)
            ;
        // Enable: clear any pending ADRDY flag in ISR (write ADRDY), set ADEN
        // in CR, and wait for ADRDY.
        // Enable ADC
        adc->ISR = ADC_ISR_ADRDY;
        adc->ISR; // Dummy read to make sure write is flushed
        adc->CR = CR_FLAGS | ADC_CR_ADEN;
        while (!(adc->ISR & ADC_ISR_ADRDY))
            ;
    }

    // The temperature channel needs TSEN in the common ADC control
    // register; any other pin is switched to analog mode (no pull).
    if (pin == ADC_TEMPERATURE_PIN)
        ADC1_COMMON->CCR = ADC_CCR_TSEN;
    else
        gpio_peripheral(pin, GPIO_ANALOG, 0);

    // Return the channel mask used later by sample, read and cancel.
    return (struct gpio_adc){ .chan = 1 << chan };
}

// Argument g: the value returned by gpio_adc_setup(). Called by the
// generic ADC polling code. Starts a conversion on ADC1 when none is
// running (writes CHSELR and sets ADSTART in CR).
// Try to sample a value. Returns zero if sample ready, otherwise
// returns the number of clock ticks the caller should wait before
// retrying this function.
uint32_t
gpio_adc_sample(struct gpio_adc g)
{
    ADC_TypeDef *adc = ADC1;
    // A conversion is still running (ADSTART set): ask caller to retry.
    if (adc->CR & ADC_CR_ADSTART)
        goto need_delay;
    // End of conversion: the result is ours only if CHSELR still selects
    // our channel; otherwise it belongs to another user, so wait.
    if (adc->ISR & ADC_ISR_EOC) {
        if (adc->CHSELR == g.chan)
            return 0;
        goto need_delay;
    }
// stm32g0: a channel change is applied by writing CHSELR and waiting for
// the CCRDY flag (cleared first by writing it in ISR). Other chips just
// write CHSELR.
#if CONFIG_MACH_STM32G0
    if (adc->CHSELR != g.chan) {
        adc->ISR = ADC_ISR_CCRDY;
        adc->CHSELR = g.chan;
        while (!(adc->ISR & ADC_ISR_CCRDY))
            ;
    }
#else
    adc->CHSELR = g.chan;
#endif
    // Start the conversion on the selected channel.
    adc->CR = CR_FLAGS | ADC_CR_ADSTART;

// Not ready: tell the caller to retry after 10 microseconds.
need_delay:
    return timer_from_us(10);
}

// Argument g is not used. Returns the ADC1 DR data register. Called by
// the generic ADC code after gpio_adc_sample() returned zero, and by
// gpio_adc_cancel_sample().
// Read a value; use only after gpio_adc_sample() returns zero
uint16_t
gpio_adc_read(struct gpio_adc g)
{
    ADC_TypeDef *adc = ADC1;
    return adc->DR;
}

// Argument g: the value returned by gpio_adc_setup(). Called by the
// generic ADC code. With interrupts disabled, if CHSELR still selects
// this channel: stop a running conversion (ADSTP in CR) and, if EOC is
// set, read DR so the stale result is consumed.
// Cancel a sample that may have been started with gpio_adc_sample()
void
gpio_adc_cancel_sample(struct gpio_adc g)
{
    ADC_TypeDef *adc = ADC1;
    irqstatus_t flag = irq_save();
    if (adc->CHSELR == g.chan) {
        if (adc->CR & ADC_CR_ADSTART)
            adc->CR = CR_FLAGS | ADC_CR_ADSTP;
        if (adc->ISR & ADC_ISR_EOC)
            gpio_adc_read(g);
    }
    irq_restore(flag);
}
