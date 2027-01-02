#ifndef __GENERIC_SERIAL_IRQ_H
#define __GENERIC_SERIAL_IRQ_H

#include <stdint.h> // uint32_t

// Callback provided by board specific code: enable the transmit interrupt.
// callback provided by board specific code
void serial_enable_tx_irq(void);

// Provided by serial_irq.c for the board's serial interrupt handler:
// serial_rx_byte stores a received byte; serial_get_tx_byte fetches the
// next byte to send (returns 0 and fills *pdata, or -1 if none).
// serial_irq.c
void serial_rx_byte(uint_fast8_t data);
int serial_get_tx_byte(uint8_t *pdata);

#endif // serial_irq.h
