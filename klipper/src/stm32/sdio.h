#ifndef __STM32_SDIO_H
#define __STM32_SDIO_H

#include <stdint.h> // uint32_t

// Handle for an SDIO controller: points to its register block.
struct sdio_config {
    void *sdio;
};
// Interface of sdio.c.  sdio_setup() initialises the controller;
// sdio_send_cmd() and sdio_send_command() issue commands;
// sdio_prepare_data_transfer(), sdio_read_data() and sdio_write_data() move
// data blocks; sdio_set_speed() sets the clock divider.  The uint8_t returns
// are SDIO_OK (0) or an error code from the enum in sdio.c.
struct sdio_config sdio_setup(uint32_t bus);
void sdio_send_cmd(struct sdio_config sdio, uint8_t cmd, uint32_t argument
                   , uint8_t wait);
uint8_t sdio_send_command(struct sdio_config sdio_config, uint8_t cmd
                          , uint32_t argument, uint8_t wait
                          , uint8_t *response_data
                          , uint8_t *response_data_len);
uint8_t sdio_prepare_data_transfer(struct sdio_config sdio_config, uint8_t read
                                   , uint32_t numblocks, uint32_t blocksize
                                   , uint32_t timeout);
uint8_t sdio_read_data(struct sdio_config sdio_config, uint8_t *data
                       , uint32_t numblocks, uint32_t blocksize);
uint8_t sdio_write_data(struct sdio_config sdio_config, uint8_t *data
                        , uint32_t numblocks, uint32_t blocksize);
void sdio_set_speed(struct sdio_config sdio_config, uint32_t speed);

#endif // sdio.h
