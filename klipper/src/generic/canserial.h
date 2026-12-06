#ifndef __CANSERIAL_H__
#define __CANSERIAL_H__

// Identifiers used for CAN "admin" traffic: commands from the host are sent
// to CANBUS_ID_ADMIN and responses use CANBUS_ID_ADMIN_RESP.
#include <stdint.h> // uint32_t

#define CANBUS_ID_ADMIN 0x3f0
#define CANBUS_ID_ADMIN_RESP 0x3f1
// Functions implemented in canserial.c. canserial_notify_tx wakes the
// transmit task; canserial_process_data takes a received frame (called from
// the CAN receive path); canserial_set_uuid derives the 6 byte chip UUID
// from raw_uuid (raw_uuid_len bytes).

// canserial.c
void canserial_notify_tx(void);
struct canbus_msg;
void canserial_process_data(struct canbus_msg *msg);
void canserial_set_uuid(uint8_t *raw_uuid, uint32_t raw_uuid_len);

#endif // canserial.h
