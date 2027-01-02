// Support for extracting the hardware chip id on stm32
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "generic/canserial.h" // canserial_set_uuid
#include "generic/usb_cdc.h" // usb_fill_serial
#include "generic/usbstd.h" // usb_string_descriptor
#include "internal.h" // UID_BASE
#include "sched.h" // DECL_INIT

// Length in bytes of the chip unique id read from UID_BASE.
#define CHIP_UID_LEN 12

// USB string descriptor holding the serial number text derived from the chip
// id, followed by its UTF-16 character storage (two entries per id byte).
static struct {
    struct usb_string_descriptor desc;
    uint16_t data[CHIP_UID_LEN * 2];
} cdc_chipid;

// Return the serial number string descriptor. Returns the descriptor filled by
// chipid_init().
struct usb_string_descriptor *
usbserial_get_serialid(void)
{
   return &cdc_chipid.desc;
}

// Fill the USB serial number descriptor from the chip unique id (when
// CONFIG_USB_SERIAL_NUMBER_CHIPID is set) and, with CONFIG_CANBUS, give the
// same id to the CAN serial code as the node uuid. Runs at startup through
// DECL_INIT. Only reads the id memory at UID_BASE.
void
chipid_init(void)
{
    if (CONFIG_USB_SERIAL_NUMBER_CHIPID)
        usb_fill_serial(&cdc_chipid.desc, ARRAY_SIZE(cdc_chipid.data)
                        , (void*)UID_BASE);
    if (CONFIG_CANBUS)
        canserial_set_uuid((void*)UID_BASE, CHIP_UID_LEN);
}
DECL_INIT(chipid_init);
