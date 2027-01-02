#ifndef __GENERIC_GPIO_H
#define __GENERIC_GPIO_H

#include <stdint.h> // uint8_t

// Output pin handle.  pin is the board specific pin number.
struct gpio_out {
    uint8_t pin;
};
// Output pin API, implemented by board code:
//   gpio_out_setup   configure pin as an output with initial value val
//   gpio_out_reset   reconfigure the output with value val
//   gpio_out_toggle_noirq / gpio_out_toggle   invert the output
//   gpio_out_write   set the output to val
struct gpio_out gpio_out_setup(uint8_t pin, uint8_t val);
void gpio_out_reset(struct gpio_out g, uint8_t val);
void gpio_out_toggle_noirq(struct gpio_out g);
void gpio_out_toggle(struct gpio_out g);
void gpio_out_write(struct gpio_out g, uint8_t val);

// Input pin handle.  pin is the board specific pin number.
struct gpio_in {
    uint8_t pin;
};
// Input pin API, implemented by board code:
//   gpio_in_setup / gpio_in_reset   configure pin as an input; pull_up
//                                   selects the pull-up setting
//   gpio_in_read                    return the pin value
struct gpio_in gpio_in_setup(uint8_t pin, int8_t pull_up);
void gpio_in_reset(struct gpio_in g, int8_t pull_up);
uint8_t gpio_in_read(struct gpio_in g);

// PWM pin handle.  pin is the board specific pin number.
struct gpio_pwm {
    uint8_t pin;
};
// PWM API, implemented by board code: gpio_pwm_setup configures pin with
// the given cycle_time and initial value val; gpio_pwm_write sets val.
struct gpio_pwm gpio_pwm_setup(uint8_t pin, uint32_t cycle_time, uint8_t val);
void gpio_pwm_write(struct gpio_pwm g, uint8_t val);

// ADC pin handle.  pin is the board specific pin number.
struct gpio_adc {
    uint8_t pin;
};
// ADC API, implemented by board code: gpio_adc_setup configures pin;
// gpio_adc_sample and gpio_adc_read take a sample and return its result
// (uint32_t and uint16_t); gpio_adc_cancel_sample cancels a sample.
struct gpio_adc gpio_adc_setup(uint8_t pin);
uint32_t gpio_adc_sample(struct gpio_adc g);
uint16_t gpio_adc_read(struct gpio_adc g);
void gpio_adc_cancel_sample(struct gpio_adc g);

// SPI configuration handle; cfg holds the board specific value.
struct spi_config {
    uint32_t cfg;
};
// SPI API, implemented by board code: spi_setup builds a configuration for
// bus, mode and rate; spi_prepare selects it; spi_transfer moves len bytes
// through data, with receive_data telling whether to store the received
// bytes.
struct spi_config spi_setup(uint32_t bus, uint8_t mode, uint32_t rate);
void spi_prepare(struct spi_config config);
void spi_transfer(struct spi_config config, uint8_t receive_data
                  , uint8_t len, uint8_t *data);

#endif // gpio.h
