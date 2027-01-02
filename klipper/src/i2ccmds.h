#ifndef __I2CCMDS_H
#define __I2CCMDS_H

#include <inttypes.h>
#include "board/gpio.h" // i2c_config

// One I2C device. i2c_config: hardware bus handle. i2c_software: software
// bus object, used when flags has the software bit. flags: which bus kind
// is bound (see IF_SOFTWARE / IF_HARDWARE in i2ccmds.c).
struct i2cdev_s {
    struct i2c_config i2c_config;
    struct i2c_software *i2c_software;
    uint8_t flags;
};

// Look up the i2cdev_s registered under oid by config_i2c.
struct i2cdev_s *i2cdev_oid_lookup(uint8_t oid);
// Bind a device to a software I2C bus object.
void i2cdev_set_software_bus(struct i2cdev_s *i2c, struct i2c_software *is);

#endif
