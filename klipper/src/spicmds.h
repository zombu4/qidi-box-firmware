#ifndef __SPICMDS_H
#define __SPICMDS_H

#include <stdint.h> // uint8_t

// Look up the spidev_s registered under oid.
struct spidev_s *spidev_oid_lookup(uint8_t oid);
struct spi_software;
// Bind a device to a software SPI bus object.
void spidev_set_software_bus(struct spidev_s *spi, struct spi_software *ss);
// Returns non-zero if the device has a chip select pin.
int spidev_have_cs_pin(struct spidev_s *spi);
// Returns the chip select pin of the device.
struct gpio_out spidev_get_cs_pin(struct spidev_s *spi);
// Transfer data_len bytes; replaces data with received bytes when
// receive_data is non-zero.
void spidev_transfer(struct spidev_s *spi, uint8_t receive_data
                     , uint8_t data_len, uint8_t *data);

#endif // spicmds.h
