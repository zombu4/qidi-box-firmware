// Wrapper functions connecting canserial.c to low-level can hardware
//
// Copyright (C) 2022  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_CANBUS_FREQUENCY
#include "canbus.h" // canhw_send
#include "canserial.h" // canserial_notify_tx
// Export the configured CAN bus frequency to the host as a constant.
#include "command.h" // DECL_CONSTANT

// Send a CAN frame via the board hardware callback. Returns the result of
// canhw_send. Called by code that includes canbus.h.
DECL_CONSTANT("CANBUS_FREQUENCY", CONFIG_CANBUS_FREQUENCY);

int
canbus_send(struct canbus_msg *msg)
{
    return canhw_send(msg);
// Set the receive filter id by calling the board hardware callback.
// Argument: id - CAN identifier to accept.
}

void
canbus_set_filter(uint32_t id)
{
    canhw_set_filter(id);
// Wake the serial layer's transmit task (forwards to canserial_notify_tx).
}

void
canbus_notify_tx(void)
{
    canserial_notify_tx();
// Pass a received CAN frame to the serial layer. Argument: msg - the frame.
// Forwards to canserial_process_data.
}

void
canbus_process_data(struct canbus_msg *msg)
{
    canserial_process_data(msg);
}
