// Support for standard serial port over USB emulation
//
// Copyright (C) 2018  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memmove
#include "autoconf.h" // CONFIG_USB_VENDOR_ID
#include "board/misc.h" // console_sendf
#include "board/pgm.h" // PROGMEM
#include "board/usb_cdc_ep.h" // USB_CDC_EP_BULK_IN
#include "byteorder.h" // cpu_to_le16
#include "command.h" // output
#include "generic/usbstd.h" // struct usb_device_descriptor
#include "generic/usbstd_cdc.h" // struct usb_cdc_header_descriptor
#include "sched.h" // sched_wake_task
#include "usb_cdc.h" // usb_notify_ep0
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // box_faults, console_tx_room, is_finalized
#endif
#line 18

// To debug a USB connection over UART, uncomment the two macros
// below, alter the board KConfig to "select USBSERIAL" on a serial
// UART build (so both USB and UART are enabled in a single build),
// compile the code using serial UART, add output() calls to the USB
// code as needed, deploy the new binary, and then connect via
// console.py using UART to see those output() messages.
//#define console_sendf(ce,va) console_sendf_usb(ce,va)
//#define command_find_and_dispatch(rb, rp, pc) ({*(pc) = rp; 1;})


/****************************************************************
 * Message block sending
 ****************************************************************/

// Task wake flag for the bulk IN (device to host) transmit path, and the
// staging buffer holding encoded response messages not yet sent to the
// host. transmit_pos is the number of valid bytes in transmit_buf.
static struct task_wake usb_bulk_in_wake;
#if CONFIG_QIDI_BOX_FIXES
// Critique #4: 255 bytes instead of 192, so the fault report's room
// (REPORT_ROOM, 168 bytes) leaves 87 bytes of other traffic queued instead
// of 24 before a report line waits.  transmit_pos stays a uint8_t: the
// room test in console_sendf keeps tpos + max_size, and so transmit_pos,
// at 255 or below.  Costs 63 bytes, under four host move entries.
static uint8_t transmit_buf[255], transmit_pos;
#else
#line 37
static uint8_t transmit_buf[192], transmit_pos;
#endif
#line 38

// Wake usb_bulk_in_task. Called by the board USB code when the bulk IN
// endpoint can accept data, and by this file when data is queued.
// No arguments, no return value.
void
usb_notify_bulk_in(void)
{
    sched_wake_task(&usb_bulk_in_wake);
}

// Scheduler task (DECL_TASK) that sends queued bytes in transmit_buf to the
// host. Sends at most USB_CDC_EP_BULK_IN_SIZE bytes per call through
// usb_send_bulk_in(). If the board code accepts a count (ret > 0), the
// unsent remainder is moved to the front of the buffer and the task is
// woken again. A return of 0 or less leaves the buffer unchanged.
#if CONFIG_QIDI_BOX_FIXES
// G5-2 (design v4 item 17): a bulk transfer that ends on a full
// USB_CDC_EP_BULK_IN_SIZE packet is not complete for the host until a short
// packet follows, so a reply burst ending exactly on 64 bytes waited for the
// next message.  bulk_in_zlp marks that the last packet sent was full and
// emptied the buffer; the task then sends a zero-length packet.  A busy
// endpoint returns -1 and arms the IN interrupt, which wakes the task again;
// a disabled endpoint returns 0, which also clears the flag.  New data
// supersedes the zero-length packet.  Task context only.
static uint8_t bulk_in_zlp;

void
usb_bulk_in_task(void)
{
    if (!sched_check_wake(&usb_bulk_in_wake))
        return;
    uint_fast8_t tpos = transmit_pos;
    if (!tpos) {
        if (bulk_in_zlp) {
            int_fast8_t r = usb_send_bulk_in(transmit_buf, 0);
            if (r >= 0)
                bulk_in_zlp = 0;
        }
        return;
    }
    bulk_in_zlp = 0;
    uint_fast8_t max_tpos = (tpos > USB_CDC_EP_BULK_IN_SIZE
                             ? USB_CDC_EP_BULK_IN_SIZE : tpos);
    int_fast8_t ret = usb_send_bulk_in(transmit_buf, max_tpos);
    if (ret <= 0)
        return;
    uint_fast8_t needcopy = tpos - ret;
    if (needcopy) {
        memmove(transmit_buf, &transmit_buf[ret], needcopy);
        usb_notify_bulk_in();
    } else if (ret == USB_CDC_EP_BULK_IN_SIZE) {
        bulk_in_zlp = 1;
        usb_notify_bulk_in();
    }
    transmit_pos = needcopy;
}
#else
#line 53
void
usb_bulk_in_task(void)
{
    if (!sched_check_wake(&usb_bulk_in_wake))
        return;
    uint_fast8_t tpos = transmit_pos;
    if (!tpos)
        return;
    uint_fast8_t max_tpos = (tpos > USB_CDC_EP_BULK_IN_SIZE
                             ? USB_CDC_EP_BULK_IN_SIZE : tpos);
    int_fast8_t ret = usb_send_bulk_in(transmit_buf, max_tpos);
    if (ret <= 0)
        return;
    uint_fast8_t needcopy = tpos - ret;
    if (needcopy) {
        memmove(transmit_buf, &transmit_buf[ret], needcopy);
        usb_notify_bulk_in();
    }
    transmit_pos = needcopy;
}
#endif
#line 73
DECL_TASK(usb_bulk_in_task);

// Encode and transmit a "response" message
// Arguments: ce is the command encoder describing the message and args the
// va_list of values to encode. Returns nothing. The message is dropped if
// transmit_buf has no room for the encoder's max_size. Otherwise it is
// encoded and framed at the end of transmit_buf, transmit_pos is advanced
// and usb_bulk_in_task is woken. Called by the command layer (output()
// and response sending).
void
console_sendf(const struct command_encoder *ce, va_list args)
{
    // Verify space for message
    uint_fast8_t tpos = transmit_pos, max_size = READP(ce->max_size);
#if CONFIG_QIDI_BOX_FIXES
    if (tpos + max_size > sizeof(transmit_buf)) {
        // Not enough space for message.  v3-6 (audit E3): counted, reported
        // as txd=; every direct sender is a command handler or a task, so
        // the increment has no concurrent writer.
        box_faults.tx_drop++;
        return;
    }
#else
#line 87
    if (tpos + max_size > sizeof(transmit_buf))
        // Not enough space for message
        return;
#endif
#line 90

    // Generate message
    uint8_t *buf = &transmit_buf[tpos];
    uint_fast8_t msglen = command_encode_and_frame(buf, ce, args);

    // Start message transmit
    transmit_pos = tpos + msglen;
    usb_notify_bulk_in();
}
#if CONFIG_QIDI_BOX_FIXES

// Defect O (box_autofeed.c sends from the SysTick timer; console_sendf
// above drops a message that does not fit, silently).  Fixed build: the
// report tasks ask how many bytes are free before they send, so an
// MCB_DONE is kept pending instead of being dropped.  Task context.
int
console_tx_room(void)
{
    return sizeof(transmit_buf) - transmit_pos;
}
#endif
#line 99


/****************************************************************
 * Message block reading
 ****************************************************************/

// Task wake flag for the bulk OUT (host to device) receive path, and the
// buffer collecting incoming bytes. receive_pos is the number of valid
// bytes in receive_buf that have not yet been consumed as a message.
static struct task_wake usb_bulk_out_wake;
static uint8_t receive_buf[128], receive_pos;

// Wake usb_bulk_out_task. Called by the board USB code when the bulk OUT
// endpoint has received data, and by this file while more work remains.
// No arguments, no return value.
void
usb_notify_bulk_out(void)
{
    sched_wake_task(&usb_bulk_out_wake);
}

// Scheduler task (DECL_TASK) that reads host data and dispatches commands.
// Reads up to USB_CDC_EP_BULK_OUT_SIZE bytes into receive_buf through
// usb_read_bulk_out() when that much space is free (otherwise it only
// re-wakes itself). Then it calls command_find_and_dispatch() on the
// buffered bytes; if a message was handled, pop_count bytes are removed
// from the front of the buffer and the task is woken again if bytes remain.
void
usb_bulk_out_task(void)
{
    if (!sched_check_wake(&usb_bulk_out_wake))
        return;
    // Read data
    uint_fast8_t rpos = receive_pos, pop_count;
    if (rpos + USB_CDC_EP_BULK_OUT_SIZE <= sizeof(receive_buf)) {
        int_fast8_t ret = usb_read_bulk_out(
            &receive_buf[rpos], USB_CDC_EP_BULK_OUT_SIZE);
        if (ret > 0) {
            rpos += ret;
            usb_notify_bulk_out();
        }
    } else {
        usb_notify_bulk_out();
    }
    // Process a message block
    int_fast8_t ret = command_find_and_dispatch(receive_buf, rpos, &pop_count);
    // Note on the image (its unit 0x0800f340).  gcc splits this
    // function in the image as in a build of this file: the
    // sched_check_wake() test is inlined into run_tasks ("ldrb; uxtb; cbz;
    // movs r3, #0; strb" at 0x08008854 - 0x0800885c) and the rest is the
    // unit at 0x0800f340, 830 bytes of code and a literal pool to
    // 0x0800f697, called with "bl 0x800f340" at 0x0800885e (the build's
    // usb_bulk_out_task.part.0).  command_find_and_dispatch() is inlined
    // into it, and with it QIDI's host-liveness store at 0x0800f63e, which
    // the source has in command_find_and_dispatch() (src/command.c, where
    // the reason for that place is given).  This function itself is
    // upstream's, unchanged.
    if (ret) {
        // Move buffer
        uint_fast8_t needcopy = rpos - pop_count;
        if (needcopy) {
            memmove(receive_buf, &receive_buf[pop_count], needcopy);
            usb_notify_bulk_out();
        }
        rpos = needcopy;
    }
    receive_pos = rpos;
}
DECL_TASK(usb_bulk_out_task);


/****************************************************************
 * USB descriptors
 ****************************************************************/

// Token pasting helpers: CONCAT(a, b) expands its arguments, then joins them
// (used to prefix a configuration string with u to make a UTF-16 literal).
// The USB_STR_ macros below give the manufacturer, product and serial string
// of the string descriptors; the serial string comes from the build
// configuration.
#define CONCAT1(a, b) a ## b
#define CONCAT(a, b) CONCAT1(a, b)
#define USB_STR_MANUFACTURER u"Klipper"
// QIDI MODIFICATION.  Upstream has:
//   #define USB_STR_PRODUCT CONCAT(u,CONFIG_MCU)
// which for this build would put u"stm32f401xc" here.  The image instead
// carries the UTF-16LE string "QIDI_BOX_V2_1.2.1" at 0x0801027a, immediately
// after u"Klipper" at 0x08010266, i.e. in the product string descriptor.  The
// label is not the firmware version: this image reports 02.03.01.21.  The rest
// of the device descriptor at 0x0801024c is stock, idVendor 0x1d50 and
// idProduct 0x614e being upstream's own defaults, and there is no serial
// string in flash, which is CONFIG_USB_SERIAL_NUMBER_CHIPID=y.
//
// The printer's qidiclient reads this string (udev ID_MODEL) to name the Box
// firmware in its settings menu: "QIDI_BOX_V2_1.2.1" is shown as 02.03.01.21
// (qidiclient 0x71ac10). It also compares the four numbers with the newest
// QD_MAX4_BOX_*.bin in /home/qidi/update and puts a Box on its update list
// when they differ (0x665ed8, std::stoi per field). The fixed build appends
// "-F6" (v5 used "-F5", v4 "-F4", v3 "-F3"): the menu shows 02.03.01.21-F6, while stoi
// stops at the '-', so the
// numbers still equal the stock file's and the Box is not queued for a
// stock re-flash. qidiclient writes box.cfg from the /dev/serial/by-id names,
// which carry this string.
#if CONFIG_QIDI_BOX_FIXES
#define USB_STR_PRODUCT u"QIDI_BOX_V2_1.2.1-F6"
#else
#define USB_STR_PRODUCT u"QIDI_BOX_V2_1.2.1"
#endif
#define USB_STR_SERIAL CONCAT(u,CONFIG_USB_SERIAL_NUMBER)

// String descriptor indexes, as referenced by the device descriptor
// (iManufacturer, iProduct, iSerialNumber) and by the descriptor table.
// String descriptors
enum {
    USB_STR_ID_MANUFACTURER = 1, USB_STR_ID_PRODUCT, USB_STR_ID_SERIAL,
};

// Size in bytes of the language id string descriptor: the structure size
// plus the 2 bytes of the one language id entry in data. The SIZE_cdc_string_*
// macros below compute bLength the same way for each string descriptor.
#define SIZE_cdc_string_langids (sizeof(cdc_string_langids) + 2)

// String descriptor 0: list of supported language ids (US English only).
static const struct usb_string_descriptor cdc_string_langids PROGMEM = {
    .bLength = SIZE_cdc_string_langids,
    .bDescriptorType = USB_DT_STRING,
    .data = { cpu_to_le16(USB_LANGID_ENGLISH_US) },
};

#define SIZE_cdc_string_manufacturer \
    (sizeof(cdc_string_manufacturer) + sizeof(USB_STR_MANUFACTURER) - 2)

// Manufacturer string descriptor.
static const struct usb_string_descriptor cdc_string_manufacturer PROGMEM = {
    .bLength = SIZE_cdc_string_manufacturer,
    .bDescriptorType = USB_DT_STRING,
    .data = USB_STR_MANUFACTURER,
};

#define SIZE_cdc_string_product \
    (sizeof(cdc_string_product) + sizeof(USB_STR_PRODUCT) - 2)

// Product string descriptor.
static const struct usb_string_descriptor cdc_string_product PROGMEM = {
    .bLength = SIZE_cdc_string_product,
    .bDescriptorType = USB_DT_STRING,
    .data = USB_STR_PRODUCT,
};

#define SIZE_cdc_string_serial \
    (sizeof(cdc_string_serial) + sizeof(USB_STR_SERIAL) - 2)

// Serial number string descriptor, built from the configured serial string.
// When CONFIG_USB_SERIAL_NUMBER_CHIPID is set this table entry is not used;
// see usb_req_get_descriptor and usb_fill_serial.
static const struct usb_string_descriptor cdc_string_serial PROGMEM = {
    .bLength = SIZE_cdc_string_serial,
    .bDescriptorType = USB_DT_STRING,
    .data = USB_STR_SERIAL,
};

// Device descriptor: USB 2.0, communications device class, endpoint 0 packet
// size USB_CDC_EP0_SIZE, vendor and product ids from the build
// configuration, and one configuration.
// Device descriptor
static const struct usb_device_descriptor cdc_device_descriptor PROGMEM = {
    .bLength = sizeof(cdc_device_descriptor),
    .bDescriptorType = USB_DT_DEVICE,
    .bcdUSB = cpu_to_le16(0x0200),
    .bDeviceClass = USB_CLASS_COMM,
    .bMaxPacketSize0 = USB_CDC_EP0_SIZE,
    .idVendor = cpu_to_le16(CONFIG_USB_VENDOR_ID),
    .idProduct = cpu_to_le16(CONFIG_USB_DEVICE_ID),
    .bcdDevice = cpu_to_le16(0x0100),
    .iManufacturer = USB_STR_ID_MANUFACTURER,
    .iProduct = USB_STR_ID_PRODUCT,
    .iSerialNumber = USB_STR_ID_SERIAL,
    .bNumConfigurations = 1,
};

// Config descriptor: one configuration, built as a packed structure so it is
// sent to the host as one block. It holds interface 0 (communications class,
// ACM subclass, with the CDC header, ACM and union functional descriptors and
// the interrupt IN endpoint ep1 on USB_CDC_EP_ACM) and interface 1 (data
// class 0x0A with the bulk OUT endpoint ep2 and the bulk IN endpoint ep3).
// wTotalLength is the size of the whole structure.
// Config descriptor
static const struct config_s {
    struct usb_config_descriptor config;
    struct usb_interface_descriptor iface0;
    struct usb_cdc_header_descriptor cdc_hdr;
    struct usb_cdc_acm_descriptor cdc_acm;
    struct usb_cdc_union_descriptor cdc_union;
    struct usb_endpoint_descriptor ep1;
    struct usb_interface_descriptor iface1;
    struct usb_endpoint_descriptor ep2;
    struct usb_endpoint_descriptor ep3;
} PACKED cdc_config_descriptor PROGMEM = {
    .config = {
        .bLength = sizeof(cdc_config_descriptor.config),
        .bDescriptorType = USB_DT_CONFIG,
        .wTotalLength = cpu_to_le16(sizeof(cdc_config_descriptor)),
        .bNumInterfaces = 2,
        .bConfigurationValue = 1,
        .bmAttributes = 0xC0,
        .bMaxPower = 50,
    },
    .iface0 = {
        .bLength = sizeof(cdc_config_descriptor.iface0),
        .bDescriptorType = USB_DT_INTERFACE,
        .bInterfaceNumber = 0,
        .bNumEndpoints = 1,
        .bInterfaceClass = USB_CLASS_COMM,
        .bInterfaceSubClass = USB_CDC_SUBCLASS_ACM,
        .bInterfaceProtocol = USB_CDC_ACM_PROTO_AT_V25TER,
    },
    .cdc_hdr = {
        .bLength = sizeof(cdc_config_descriptor.cdc_hdr),
        .bDescriptorType = USB_CDC_CS_INTERFACE,
        .bDescriptorSubType = USB_CDC_HEADER_TYPE,
        .bcdCDC = 0x0110,
    },
    .cdc_acm = {
        .bLength = sizeof(cdc_config_descriptor.cdc_acm),
        .bDescriptorType = USB_CDC_CS_INTERFACE,
        .bDescriptorSubType = USB_CDC_ACM_TYPE,
        .bmCapabilities = 0x06,
    },
    .cdc_union = {
        .bLength = sizeof(cdc_config_descriptor.cdc_union),
        .bDescriptorType = USB_CDC_CS_INTERFACE,
        .bDescriptorSubType = USB_CDC_UNION_TYPE,
        .bMasterInterface0 = 0,
        .bSlaveInterface0 = 1,
    },
    .ep1 = {
        .bLength = sizeof(cdc_config_descriptor.ep1),
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = USB_CDC_EP_ACM | USB_DIR_IN,
        .bmAttributes = USB_ENDPOINT_XFER_INT,
        .wMaxPacketSize = cpu_to_le16(USB_CDC_EP_ACM_SIZE),
        .bInterval = 255,
    },
    .iface1 = {
        .bLength = sizeof(cdc_config_descriptor.iface1),
        .bDescriptorType = USB_DT_INTERFACE,
        .bInterfaceNumber = 1,
        .bNumEndpoints = 2,
        .bInterfaceClass = 0x0A,
    },
    .ep2 = {
        .bLength = sizeof(cdc_config_descriptor.ep2),
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = USB_CDC_EP_BULK_OUT,
        .bmAttributes = USB_ENDPOINT_XFER_BULK,
        .wMaxPacketSize = cpu_to_le16(USB_CDC_EP_BULK_OUT_SIZE),
    },
    .ep3 = {
        .bLength = sizeof(cdc_config_descriptor.ep3),
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = USB_CDC_EP_BULK_IN | USB_DIR_IN,
        .bmAttributes = USB_ENDPOINT_XFER_BULK,
        .wMaxPacketSize = cpu_to_le16(USB_CDC_EP_BULK_IN_SIZE),
    },
};

// List of available descriptors: each entry gives the request wValue and
// wIndex that select a descriptor, a pointer to it and its size in bytes.
// Searched by usb_req_get_descriptor. The serial string entry exists only
// when the serial number is not taken from the chip id.
// List of available descriptors
static const struct descriptor_s {
    uint_fast16_t wValue;
    uint_fast16_t wIndex;
    const void *desc;
    uint_fast8_t size;
} cdc_descriptors[] PROGMEM = {
    { USB_DT_DEVICE<<8, 0x0000,
      &cdc_device_descriptor, sizeof(cdc_device_descriptor) },
    { USB_DT_CONFIG<<8, 0x0000,
      &cdc_config_descriptor, sizeof(cdc_config_descriptor) },
    { USB_DT_STRING<<8, 0x0000,
      &cdc_string_langids, SIZE_cdc_string_langids },
    { (USB_DT_STRING<<8) | USB_STR_ID_MANUFACTURER, USB_LANGID_ENGLISH_US,
      &cdc_string_manufacturer, SIZE_cdc_string_manufacturer },
    { (USB_DT_STRING<<8) | USB_STR_ID_PRODUCT, USB_LANGID_ENGLISH_US,
      &cdc_string_product, SIZE_cdc_string_product },
#if !CONFIG_USB_SERIAL_NUMBER_CHIPID
    { (USB_DT_STRING<<8) | USB_STR_ID_SERIAL, USB_LANGID_ENGLISH_US,
      &cdc_string_serial, SIZE_cdc_string_serial },
#endif
};

// Fill in a USB serial string descriptor from a chip id
// Arguments: desc is the descriptor to fill, strlen the number of UTF-16
// characters to produce and id points to the id bytes. Sets bLength and
// bDescriptorType, then writes each id nibble (high nibble first) as an
// upper case hexadecimal character into desc->data. No return value.
// Called by board code that builds the chip-id based serial string.
void
usb_fill_serial(struct usb_string_descriptor *desc, int strlen, void *id)
{
    desc->bLength = sizeof(*desc) + strlen * sizeof(desc->data[0]);
    desc->bDescriptorType = USB_DT_STRING;

    uint8_t *src = id;
    int i;
    for (i = 0; i < strlen; i++) {
        uint8_t c = i & 1 ? src[i/2] & 0x0f : src[i/2] >> 4;
        desc->data[i] = c < 10 ? c + '0' : c - 10 + 'A';
    }
}


/****************************************************************
 * USB endpoint 0 control message handling
 ****************************************************************/

// State tracking: flag bits for the endpoint 0 transfer in progress.
// UX_READ receives data from the host, UX_SEND sends data from RAM,
// UX_SEND_PROGMEM sends data from program memory, and UX_SEND_ZLP requests
// a final zero-length packet when the data ends on a full packet.
// State tracking
enum {
    UX_READ = 1<<0, UX_SEND = 1<<1, UX_SEND_PROGMEM = 1<<2, UX_SEND_ZLP = 1<<3
};

// Saved state of a transfer that could not finish (interface busy):
// data pointer, remaining size and flags. usb_xfer_flags of zero means no
// transfer is pending.
static void *usb_xfer_data;
static uint8_t usb_xfer_size, usb_xfer_flags;
#if CONFIG_QIDI_BOX_FIXES
// G5-3 (design v4 item 18): a SET_LINE_CODING whose data stage is still
// in flight (usb_xfer_flags has UX_READ); check_reboot runs once the data
// has arrived, in usb_ep0_task.  Cleared by a stall.
static uint8_t line_coding_pending;
#endif
#line 430

// Set the USB "stall" condition
// Stalls endpoint 0 through usb_stall_ep0() and cancels any pending
// transfer. No arguments, no return value. Used on invalid requests.
static void
usb_do_stall(void)
{
    usb_stall_ep0();
    usb_xfer_flags = 0;
#if CONFIG_QIDI_BOX_FIXES
    line_coding_pending = 0;              // G5-3: the data never arrived
#endif
#line 439
}

// Transfer data on the usb endpoint 0
// Arguments: data is the buffer, size the byte count and flags a mix of the
// UX_ flags. Moves data in packets of at most USB_CDC_EP0_SIZE using the
// board callbacks. After a completed read it sends the status packet (an
// empty UX_SEND). When the board code returns -1 (busy) the state is saved
// in usb_xfer_* for usb_ep0_task to retry; any other short or failed
// result stalls endpoint 0. On completion it clears usb_xfer_flags and wakes
// usb_ep0_task. No return value.
static void
usb_do_xfer(void *data, uint_fast8_t size, uint_fast8_t flags)
{
    for (;;) {
        uint_fast8_t xs = size;
        if (xs > USB_CDC_EP0_SIZE)
            xs = USB_CDC_EP0_SIZE;
        int_fast8_t ret;
        if (flags & UX_READ)
            ret = usb_read_ep0(data, xs);
        else if (NEED_PROGMEM && flags & UX_SEND_PROGMEM)
            ret = usb_send_ep0_progmem(data, xs);
        else
            ret = usb_send_ep0(data, xs);
        if (ret == xs) {
            // Success
            data += xs;
            size -= xs;
            if (!size) {
                // Entire transfer completed successfully
                if (flags & UX_READ) {
                    // Send status packet at end of read
                    flags = UX_SEND;
                    continue;
                }
                if (xs == USB_CDC_EP0_SIZE && flags & UX_SEND_ZLP)
                    // Must send zero-length-packet
                    continue;
                usb_xfer_flags = 0;
                usb_notify_ep0();
                return;
            }
            continue;
        }
        if (ret == -1) {
            // Interface busy - retry later
            usb_xfer_data = data;
            usb_xfer_size = size;
            usb_xfer_flags = flags;
            return;
        }
        // Error
        usb_do_stall();
        return;
    }
}

// Handle a GET_DESCRIPTOR request.
// Argument: req is the setup packet. Only a device-to-host request
// (bRequestType equal to USB_DIR_IN) is accepted. Looks up wValue and wIndex
// in cdc_descriptors; for the chip-id serial string it uses the descriptor
// from usbserial_get_serialid() instead. The size is limited to wLength; if
// the data is shorter than wLength a zero-length packet may be needed
// (UX_SEND_ZLP). Starts the transfer, or stalls when nothing matches.
static void
usb_req_get_descriptor(struct usb_ctrlrequest *req)
{
    if (req->bRequestType != USB_DIR_IN)
        goto fail;
    void *desc = NULL;
    uint_fast8_t flags, size, i;
    for (i=0; i<ARRAY_SIZE(cdc_descriptors); i++) {
        const struct descriptor_s *d = &cdc_descriptors[i];
        if (READP(d->wValue) == req->wValue
            && READP(d->wIndex) == req->wIndex) {
            flags = NEED_PROGMEM ? UX_SEND_PROGMEM : UX_SEND;
            size = READP(d->size);
            desc = (void*)READP(d->desc);
        }
    }
    if (CONFIG_USB_SERIAL_NUMBER_CHIPID
        && req->wValue == ((USB_DT_STRING<<8) | USB_STR_ID_SERIAL)
        && req->wIndex == USB_LANGID_ENGLISH_US) {
            struct usb_string_descriptor *usbserial_serialid;
            usbserial_serialid = usbserial_get_serialid();
            flags = UX_SEND;
            size = usbserial_serialid->bLength;
            desc = (void*)usbserial_serialid;
    }
    if (desc) {
        if (size > req->wLength)
            size = req->wLength;
        else if (size < req->wLength)
            flags |= UX_SEND_ZLP;
        usb_do_xfer(desc, size, flags);
        return;
    }
fail:
    usb_do_stall();
}

// Handle a SET_ADDRESS request.
// Argument: req is the setup packet. Stalls unless bRequestType, wIndex and
// wLength are all zero; otherwise passes wValue to usb_set_address().
static void
usb_req_set_address(struct usb_ctrlrequest *req)
{
    if (req->bRequestType || req->wIndex || req->wLength) {
        usb_do_stall();
        return;
    }
    usb_set_address(req->wValue);
}

// Handle a SET_CONFIGURATION request.
// Argument: req is the setup packet. Only configuration 1 is accepted (other
// values or non-zero fields stall). Calls usb_set_configure() so the board
// code enables the endpoints, wakes the bulk tasks and sends the empty
// status packet.
static void
usb_req_set_configuration(struct usb_ctrlrequest *req)
{
    if (req->bRequestType || req->wValue != 1 || req->wIndex || req->wLength) {
        usb_do_stall();
        return;
    }
    usb_set_configure();
    usb_notify_bulk_in();
    usb_notify_bulk_out();
    usb_do_xfer(NULL, 0, UX_SEND);
}

// Current line coding (rate, format, parity, data bits) last set by the host,
// and the control line state bits last set by the host.
static struct usb_cdc_line_coding line_coding;
static uint8_t line_control_state;

// Check for an Arduino style bootloader request.
// Does nothing unless CONFIG_HAVE_BOOTLOADER_REQUEST is set. When the
// line rate is 1200 and bit 0 of the control line state is clear it calls
// bootloader_request(). Called after line coding or control line changes.
static void
check_reboot(void)
{
    if (!CONFIG_HAVE_BOOTLOADER_REQUEST)
        return;
#if CONFIG_QIDI_BOX_FIXES
    if (line_coding.dwDTERate == 1200 && !(line_control_state & 0x01)) {
        // Critique #13 (overturns C-2): every outcome of the request takes
        // the Box off the bus (ROM DFU until a power cycle, QIDI's loader,
        // or a reset), and QIDI's update path never sends it (it uses the
        // Klipper reset command and its own loader protocol).  So it is
        // honoured only before klippy has configured the Box, or after a
        // shutdown; a configured, running Box ignores it and counts it
        // (dfu=).  Task context (USB control requests).
        if (!is_finalized() || sched_is_shutdown())
            bootloader_request();
        else
            box_faults.dfu_ignored++;
    }
#else
#line 571
    if (line_coding.dwDTERate == 1200 && !(line_control_state & 0x01))
        // A baud of 1200 is an Arduino style request to enter the bootloader
        bootloader_request();
#endif
#line 574
}

// Handle a CDC SET_LINE_CODING request.
// Argument: req is the setup packet. Requires bRequestType 0x21, zero wValue
// and wIndex and wLength equal to the size of line_coding; otherwise
// stalls. Reads the new line coding from the host into line_coding, then
// runs check_reboot().
static void
usb_req_set_line_coding(struct usb_ctrlrequest *req)
{
    if (req->bRequestType != 0x21 || req->wValue || req->wIndex
        || req->wLength != sizeof(line_coding)) {
        usb_do_stall();
        return;
    }
    usb_do_xfer(&line_coding, sizeof(line_coding), UX_READ);
#if CONFIG_QIDI_BOX_FIXES
    // G5-3 (design v4 item 18): with the data stage still pending (endpoint
    // busy) line_coding holds the old rate, so the 1200-baud test waits for
    // usb_ep0_task to finish the read.  A pending status stage (UX_SEND)
    // does not touch line_coding, so the test runs now.
    if (usb_xfer_flags & UX_READ)
        line_coding_pending = 1;
    else
        check_reboot();
#else
#line 590
    check_reboot();
#endif
#line 591
}

// Handle a CDC GET_LINE_CODING request.
// Argument: req is the setup packet. Requires bRequestType 0xa1, zero wValue
// and wIndex and wLength of at least the size of line_coding; otherwise
// stalls. Sends line_coding to the host.
static void
usb_req_get_line_coding(struct usb_ctrlrequest *req)
{
    if (req->bRequestType != 0xa1 || req->wValue || req->wIndex
        || req->wLength < sizeof(line_coding)) {
        usb_do_stall();
        return;
    }
    usb_do_xfer(&line_coding, sizeof(line_coding), UX_SEND);
}

// Handle a CDC SET_CONTROL_LINE_STATE request.
// Argument: req is the setup packet. Requires bRequestType 0x21 and zero
// wIndex and wLength; otherwise stalls. Stores wValue in line_control_state,
// sends the empty status packet and runs check_reboot().
static void
usb_req_set_line(struct usb_ctrlrequest *req)
{
    if (req->bRequestType != 0x21 || req->wIndex || req->wLength) {
        usb_do_stall();
        return;
    }
    line_control_state = req->wValue;
    usb_do_xfer(NULL, 0, UX_SEND);
    check_reboot();
}

// Idle state of endpoint 0: read a setup packet and dispatch it.
// Reads a struct usb_ctrlrequest with usb_read_ep0_setup(); if a complete
// packet is not available it returns. Otherwise bRequest selects the
// handler above; unknown requests stall endpoint 0. Called by
// usb_ep0_task when no transfer is pending.
static void
usb_state_ready(void)
{
    struct usb_ctrlrequest req;
    int_fast8_t ret = usb_read_ep0_setup(&req, sizeof(req));
    if (ret != sizeof(req))
        return;
    switch (req.bRequest) {
    case USB_REQ_GET_DESCRIPTOR: usb_req_get_descriptor(&req); break;
    case USB_REQ_SET_ADDRESS: usb_req_set_address(&req); break;
    case USB_REQ_SET_CONFIGURATION: usb_req_set_configuration(&req); break;
    case USB_CDC_REQ_SET_LINE_CODING: usb_req_set_line_coding(&req); break;
    case USB_CDC_REQ_GET_LINE_CODING: usb_req_get_line_coding(&req); break;
    case USB_CDC_REQ_SET_CONTROL_LINE_STATE: usb_req_set_line(&req); break;
    default: usb_do_stall(); break;
    }
}

// State tracking dispatch: wake flag for usb_ep0_task.
// State tracking dispatch
static struct task_wake usb_ep0_wake;

// Wake usb_ep0_task. Called by the board USB code on endpoint 0 events and
// by usb_do_xfer when a transfer finishes. No arguments, no return value.
void
usb_notify_ep0(void)
{
    sched_wake_task(&usb_ep0_wake);
}

// Scheduler task (DECL_TASK) for endpoint 0. If a transfer is pending
// (usb_xfer_flags non-zero) it resumes it with usb_do_xfer(); otherwise
// it handles the next setup packet with usb_state_ready().
void
usb_ep0_task(void)
{
    if (!sched_check_wake(&usb_ep0_wake))
        return;
#if CONFIG_QIDI_BOX_FIXES
    if (usb_xfer_flags) {
        usb_do_xfer(usb_xfer_data, usb_xfer_size, usb_xfer_flags);
        // G5-3 (design v4 item 18): the SET_LINE_CODING data stage is
        // complete once UX_READ is gone (usb_do_xfer switches to the
        // UX_SEND status stage); a stall cleared the flag instead.
        if (line_coding_pending && !(usb_xfer_flags & UX_READ)) {
            line_coding_pending = 0;
            check_reboot();
        }
    } else {
        usb_state_ready();
    }
#else
#line 667
    if (usb_xfer_flags)
        usb_do_xfer(usb_xfer_data, usb_xfer_size, usb_xfer_flags);
    else
        usb_state_ready();
#endif
#line 671
}
DECL_TASK(usb_ep0_task);

// Shutdown hook (DECL_SHUTDOWN): wakes all three USB tasks so they run
// once more after a shutdown. No arguments, no return value.
void
usb_shutdown(void)
{
    usb_notify_bulk_in();
    usb_notify_bulk_out();
    usb_notify_ep0();
}
DECL_SHUTDOWN(usb_shutdown);
