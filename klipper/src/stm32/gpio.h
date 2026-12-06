#ifndef __STM32_GPIO_H
#define __STM32_GPIO_H

#include <stdint.h> // uint32_t

// Output pin handle: regs points to the GPIO port registers and bit is the
// single-bit mask of the pin within the port.
struct gpio_out {
    void *regs;
    uint32_t bit;
};
// Output pin functions, implemented in gpio.c.
struct gpio_out gpio_out_setup(uint32_t pin, uint32_t val);
void gpio_out_reset(struct gpio_out g, uint32_t val);
void gpio_out_toggle_noirq(struct gpio_out g);
void gpio_out_toggle(struct gpio_out g);
void gpio_out_write(struct gpio_out g, uint32_t val);

// Input pin handle: same layout as struct gpio_out.
struct gpio_in {
    void *regs;
    uint32_t bit;
};
// Input pin functions, implemented in gpio.c.
struct gpio_in gpio_in_setup(uint32_t pin, int32_t pull_up);
void gpio_in_reset(struct gpio_in g, int32_t pull_up);
uint8_t gpio_in_read(struct gpio_in g);

// Hardware PWM channel handle: reg points to the timer compare register (CCRx)
// of the channel.
struct gpio_pwm {
  void *reg;
};
// Hardware PWM functions, implemented in hard_pwm.c.
struct gpio_pwm gpio_pwm_setup(uint8_t pin, uint32_t cycle_time, uint8_t val);
void gpio_pwm_write(struct gpio_pwm g, uint32_t val);

// ADC channel handle: adc points to the ADC block, chan is the channel number.
struct gpio_adc {
    void *adc;
    uint32_t chan;
};
// ADC functions, implemented in adc.c.
struct gpio_adc gpio_adc_setup(uint32_t pin);
uint32_t gpio_adc_sample(struct gpio_adc g);
uint16_t gpio_adc_read(struct gpio_adc g);
void gpio_adc_cancel_sample(struct gpio_adc g);

// SPI bus handle: spi points to the SPI registers, spi_cr1 is the CR1 value to
// load for the selected mode and rate.
struct spi_config {
    void *spi;
    uint32_t spi_cr1;
};
// SPI functions.
struct spi_config spi_setup(uint32_t bus, uint8_t mode, uint32_t rate);
void spi_prepare(struct spi_config config);
void spi_transfer(struct spi_config config, uint8_t receive_data
                  , uint8_t len, uint8_t *data);

// I2C device handle: i2c points to the I2C registers, addr is the device
// address.
struct i2c_config {
    void *i2c;
    uint8_t addr;
};

// I2C functions.
struct i2c_config i2c_setup(uint32_t bus, uint32_t rate, uint8_t addr);
void i2c_write(struct i2c_config config, uint8_t write_len, uint8_t *write);
void i2c_read(struct i2c_config config, uint8_t reg_len, uint8_t *reg
              , uint8_t read_len, uint8_t *read);

#endif // gpio.h
