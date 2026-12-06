#ifndef __GENERIC_MISC_H
#define __GENERIC_MISC_H

#include <stdarg.h> // va_list
#include <stdint.h> // uint8_t

// console_sendf: encode and send a response message; ce is the encoder
//   description and args the argument list.
// console_receive_buffer: return the board's receive buffer.
struct command_encoder;
void console_sendf(const struct command_encoder *ce, va_list args);
void *console_receive_buffer(void);

// timer_from_us: convert microseconds to clock ticks.
// timer_is_before: true if time1 is earlier than time2 (wrap safe).
// timer_read_time: current time in clock ticks.
// timer_kick: make the timer code dispatch as soon as possible.
uint32_t timer_from_us(uint32_t us);
uint8_t timer_is_before(uint32_t time1, uint32_t time2);
uint32_t timer_read_time(void);
void timer_kick(void);

// Start and end addresses of the RAM available for dynamic allocation.
void *dynmem_start(void);
void *dynmem_end(void);

// CRC-16 (CCITT) of the first len bytes at buf.
uint16_t crc16_ccitt(uint8_t *buf, uint_fast8_t len);

// Reboot into the bootloader (board specific).
void bootloader_request(void);

#endif // misc.h
