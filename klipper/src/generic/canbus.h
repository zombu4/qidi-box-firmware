// Interface between the generic CAN serial code (canserial.c), the wrapper
// functions in canbus.c and the board specific CAN hardware code.
#ifndef __CANBUS_H__
#define __CANBUS_H__

#include <stdint.h> // uint32_t

// One CAN frame: identifier, data length code and up to 8 data bytes.
// The data bytes can be accessed as bytes or as two 32-bit words.
struct canbus_msg {
    // CAN identifier; bits 30 and 31 may carry the CANMSG_ID_RTR and
    // CANMSG_ID_EFF flags below
    uint32_t id;
    // Data length code as received or to be sent (may be larger than 8; use
    // CANMSG_DATA_LEN() to obtain the number of valid data bytes)
    uint32_t dlc;
    union {
        uint8_t data[8];
        uint32_t data32[2];
    };
};

// Flag bit in a message id: remote transmission request frame
#define CANMSG_ID_RTR (1<<30)
// Flag bit in a message id: extended (29-bit) frame format
#define CANMSG_ID_EFF (1<<31)

// Number of valid data bytes in msg: dlc, limited to a maximum of 8
#define CANMSG_DATA_LEN(msg) ((msg)->dlc > 8 ? 8 : (msg)->dlc)

// Callbacks provided by board specific code (declared here, implemented
// by the hardware driver). canhw_send queues msg for transmission on the
// bus; canhw_set_filter programs the receive filter for the given id.
// callbacks provided by board specific code
int canhw_send(struct canbus_msg *msg);
void canhw_set_filter(uint32_t id);

// Functions implemented in canbus.c (or by usb_canbus.c in bridge mode).
// canbus_send transmits msg (returns > 0 when sent, <= 0 when it must be
// retried); canbus_set_filter sets the receive id; canbus_notify_tx wakes
// transmit processing; canbus_process_data accepts a received frame.
// canbus.c
int canbus_send(struct canbus_msg *msg);
void canbus_set_filter(uint32_t id);
void canbus_notify_tx(void);
void canbus_process_data(struct canbus_msg *msg);

#endif // canbus.h
