# Main code build rules

# QIDI's modules live in src/qidi, which is a symlink to ../../src - the
# recovered QIDI sources are kept out of the vendored upstream tree so that it
# stays plainly separable from QIDI's own code.  dirs-y gives the build its
# object directory and its dependency-file glob.
dirs-y += src/qidi

# The ORDER of the src-y entries below is itself recovered, from the message
# ids: Klipper numbers commands in link order (each object's own declarations
# in reverse source order), and the firmware's dictionary ids fix the order in
# which the command-bearing objects were linked.  It is why QIDI's modules are
# interleaved with upstream's rather than listed together, and why upstream's
# lines are split per file.  Do not "tidy" it: reordering changes message ids.
# Core modules: scheduler, command dispatch, base commands and debug commands.
# The following lines add modules whose own commands are built only if the
# board's Kconfig selects the matching HAVE_ or WANT_ symbol.
src-y += sched.c command.c basecmd.c debugcmds.c
# Startup pin setup, built for boards with GPIO.
src-$(CONFIG_HAVE_GPIO) += initial_pins.c
src-y += qidi/box_static_out.c qidi/box_rfid.c qidi/box_autofeed.c
# GPIO command module.
src-$(CONFIG_HAVE_GPIO) += gpiocmds.c
src-y += qidi/box_stepper_ext.c
# Stepper, endstop and trsync command modules.
src-$(CONFIG_HAVE_GPIO) += stepper.c endstop.c trsync.c
# Command modules for ADC, SPI, SDIO, I2C and hardware PWM, each built only when
# the board provides that peripheral.
src-$(CONFIG_HAVE_GPIO_ADC) += adccmds.c
src-$(CONFIG_HAVE_GPIO_SPI) += spicmds.c
src-$(CONFIG_HAVE_GPIO_SDIO) += sdiocmds.c
src-$(CONFIG_HAVE_GPIO_I2C) += i2ccmds.c
src-$(CONFIG_HAVE_GPIO_HARD_PWM) += pwmcmds.c

# Modules that bit-bang GPIO pins (WANT_GPIO_BITBANGING), then software SPI and
# I2C, and the shared bulk sensor module (NEED_SENSOR_BULK).
src-$(CONFIG_WANT_GPIO_BITBANGING) += buttons.c tmcuart.c neopixel.c
src-y += qidi/box_irq_button.c
src-$(CONFIG_WANT_GPIO_BITBANGING) += pulse_counter.c
src-$(CONFIG_WANT_SOFTWARE_SPI) += spi_software.c
src-$(CONFIG_WANT_SOFTWARE_I2C) += i2c_software.c
src-$(CONFIG_NEED_SENSOR_BULK) += sensor_bulk.c

# QIDI MODIFICATION.  Upstream also has, between the two blocks above:
#
#   src-$(CONFIG_WANT_DISPLAYS) += lcd_st7920.c lcd_hd44780.c
#   sensors-src-$(CONFIG_HAVE_GPIO_SPI) := thermocouple.c sensor_adxl345.c \
#       sensor_angle.c
#   sensors-src-$(CONFIG_HAVE_GPIO_I2C) += sensor_mpu9250.c
#   src-$(CONFIG_WANT_SENSORS) += $(sensors-src-y)
#   src-$(CONFIG_WANT_LIS2DW) += sensor_lis2dw.c
#   src-$(CONFIG_WANT_LDC1612) += sensor_ldc1612.c
#
# Those objects are not in the Box image, and the evidence is the firmware's
# own protocol dictionary: it declares no command of lcd_st7920.c,
# lcd_hd44780.c, thermocouple.c, sensor_adxl345.c, sensor_angle.c,
# sensor_mpu9250.c, sensor_lis2dw.c or sensor_ldc1612.c, while it does declare
# commands of every other file listed in this Makefile (adccmds.c, basecmd.c,
# buttons.c, debugcmds.c, endstop.c, gpiocmds.c, i2c_software.c, i2ccmds.c,
# neopixel.c, pulse_counter.c, pwmcmds.c, sdiocmds.c, spi_software.c,
# spicmds.c, stepper.c, tmcuart.c, trsync.c).
#
# This cannot be a .config difference.  For CONFIG_MACH_STM32F401 the stm32
# Kconfig selects HAVE_LIMITED_CODE_SIZE only on STM32F031 and STM32F042
# (src/stm32/Kconfig line 18), so the "Optional features (to reduce code size)"
# menu that would offer WANT_DISPLAYS, WANT_SENSORS, WANT_LIS2DW and
# WANT_LDC1612 as prompts is not presented at all, and those symbols keep their
# "default y".  The only way to reach the image's file set is to change this
# Makefile - or to delete the source files, which has the same effect here.
# The image does not show which of the two QIDI did.
#
# sensor_bulk.c stays compiled, because CONFIG_NEED_SENSOR_BULK still follows
# CONFIG_WANT_SENSORS, which is still y.  Nothing is left to call it, so its
# two sendf() call sites are unreferenced and the linker discards their encoder
# structs - which is why sensor_bulk_status (id 135) and sensor_bulk_data
# (id 136) are declared in the dictionary but cannot be sent by this firmware.

# QIDI's own modules (listed in the src-y block above).  None of these
# commands exists in any upstream Klipper
# version (checked with git log --all -S over upstream's whole history).  No
# Kconfig symbol can be recovered for them: the image carries no Kconfig, so
# whether QIDI gated them on a symbol is unknown and they are compiled
# unconditionally here, which matches the image.

# QIDI Box defect fixes: the fault report module exists only in the fixed
# build (CONFIG_QIDI_BOX_FIXES=y).  Appended after every other entry so the
# stock build's file list and link order are untouched.
src-$(CONFIG_QIDI_BOX_FIXES) += qidi/box_fix_report.c
