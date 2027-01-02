// Support for Linux "gs_usb" CANbus adapter emulation
//
// Copyright (C) 2018-2022  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memmove
#include "autoconf.h" // CONFIG_USB_VENDOR_ID
#include "board/canbus.h" // canbus_notify_tx
#include "board/canserial.h" // canserial_notify_tx
#include "board/io.h" // readl
#include "board/misc.h" // console_sendf
#include "board/pgm.h" // PROGMEM
#include "board/usb_cdc_ep.h" // USB_CDC_EP_BULK_IN
#include "byteorder.h" // cpu_to_le16
#include "command.h" // DECL_CONSTANT
#include "generic/usbstd.h" // struct usb_device_descriptor
#include "sched.h" // sched_wake_task
#include "usb_cdc.h" // usb_notify_ep0


/****************************************************************
 * Overview: this file makes the board look like a Linux "gs_usb" CAN
 * adapter on USB. Frames from the host are routed to the CAN hardware
 * and/or to the local canserial code; frames received from the CAN
 * hardware are forwarded to the host.
 ****************************************************************/
/****************************************************************
 * Linux "gs_usb" definitions
 ****************************************************************/

// USB vendor and product id reported in the device descriptor
#define USB_GSUSB_1_VENDOR_ID      0x1d50
#define USB_GSUSB_1_PRODUCT_ID     0x606f

// Vendor request codes (bRequest) of the gs_usb protocol. Only
// HOST_FORMAT, BITTIMING, MODE, BT_CONST and DEVICE_CONFIG are handled
// in usb_state_ready below; the others are stalled.
enum gs_usb_breq {
    GS_USB_BREQ_HOST_FORMAT = 0,
    GS_USB_BREQ_BITTIMING,
    GS_USB_BREQ_MODE,
    GS_USB_BREQ_BERR,
    GS_USB_BREQ_BT_CONST,
    GS_USB_BREQ_DEVICE_CONFIG,
    GS_USB_BREQ_TIMESTAMP,
    GS_USB_BREQ_IDENTIFY,
    GS_USB_BREQ_GET_USER_ID,
    GS_USB_BREQ_SET_USER_ID,
    GS_USB_BREQ_DATA_BITTIMING,
    GS_USB_BREQ_BT_CONST_EXT,
};

// Payload of GS_USB_BREQ_HOST_FORMAT (byte order word sent by host)
struct gs_host_config {
    uint32_t byte_order;
} __packed;

// Reply to GS_USB_BREQ_DEVICE_CONFIG
struct gs_device_config {
    uint8_t reserved1;
    uint8_t reserved2;
    uint8_t reserved3;
    uint8_t icount;
    uint32_t sw_version;
    uint32_t hw_version;
} __packed;

// Reply to GS_USB_BREQ_BT_CONST: bit timing limits of the adapter
struct gs_device_bt_const {
    uint32_t feature;
    uint32_t fclk_can;
    uint32_t tseg1_min;
    uint32_t tseg1_max;
    uint32_t tseg2_min;
    uint32_t tseg2_max;
    uint32_t sjw_max;
    uint32_t brp_min;
    uint32_t brp_max;
    uint32_t brp_inc;
} __packed;

// Payload of GS_USB_BREQ_BITTIMING sent by the host
struct gs_device_bittiming {
    uint32_t prop_seg;
    uint32_t phase_seg1;
    uint32_t phase_seg2;
    uint32_t sjw;
    uint32_t brp;
} __packed;

// Payload of GS_USB_BREQ_MODE sent by the host
struct gs_device_mode {
    uint32_t mode;
    uint32_t flags;
} __packed;

// A CAN frame as exchanged with the host on the USB bulk endpoints.
// echo_id is 0xffffffff for frames not originating from the host.
struct gs_host_frame {
    uint32_t echo_id;
    uint32_t can_id;

    uint8_t can_dlc;
    uint8_t channel;
    uint8_t flags;
    uint8_t reserved;

    union {
        uint8_t data[8];
        uint32_t data32[2];
    };
} __packed;


/****************************************************************
 * Message sending
 ****************************************************************/

// Global storage. wake wakes usbcan_task. notify_local is set when a local
// send had to be retried; usb_send_busy is set while a bulk-in send failed.
// assigned_id is the id set by canbus_set_filter. host_frames is a ring of
// frames read from the host (host_push_pos/host_pull_pos), host_status
// holds HS_TX_* flags for the frame at the pull position. canhw_queue is a
// ring of frames from the CAN hardware (canhw_push_pos/canhw_pull_pos).
// Global storage
static struct usbcan_data {
    struct task_wake wake;

    // Canbus data routed locally
    uint8_t notify_local, usb_send_busy;
    uint32_t assigned_id;

    // Canbus data from host
    uint8_t host_status;
    uint32_t host_pull_pos, host_push_pos;
    struct gs_host_frame host_frames[16];

    // Data from physical canbus interface
    uint32_t canhw_pull_pos, canhw_push_pos;
    struct canbus_msg canhw_queue[32];
} UsbCan;

// Flags kept in host_status for the current host frame: still to be echoed
// back to the host, still to be sent on the CAN hardware, still to be
// delivered to the local canserial code.
enum {
    HS_TX_ECHO = 1,
    HS_TX_HW = 2,
    HS_TX_LOCAL = 4,
};

// Tell the host software that this build is a CAN bridge.
DECL_CONSTANT("CANBUS_BRIDGE", 1);

// Wake usbcan_task. Called by canserial/board code when transmit may
// proceed, and by the USB bulk notify callbacks below.
void
canbus_notify_tx(void)
{
    sched_wake_task(&UsbCan.wake);
}

// Arguments: msg - frame from the CAN hardware. The frame is queued in
// canhw_queue (dropped if the queue is full or if its id with bit 0 cleared
// equals the assigned id, which is reserved for local traffic), then the
// task is woken via usb_notify_bulk_out.
// Handle incoming data from hw canbus interface (called from IRQ handler)
void
canbus_process_data(struct canbus_msg *msg)
{
    // Add to admin command queue
    uint32_t pushp = UsbCan.canhw_push_pos;
    if (pushp - UsbCan.canhw_pull_pos >= ARRAY_SIZE(UsbCan.canhw_queue))
        // No space - drop message
        return;
    if (UsbCan.assigned_id && (msg->id & ~1) == UsbCan.assigned_id)
        // Id reserved for local
        return;
    uint32_t pos = pushp % ARRAY_SIZE(UsbCan.canhw_queue);
    memcpy(&UsbCan.canhw_queue[pos], msg, sizeof(*msg));
    UsbCan.canhw_push_pos = pushp + 1;
    usb_notify_bulk_out();
}

// Arguments: msg - frame to send. Builds a gs_host_frame and sends it on
// the bulk-in endpoint. Returns the result of usb_send_bulk_in (negative
// when the endpoint is busy).
// Send a message to the Linux host
static int
send_frame(struct canbus_msg *msg)
{
    struct gs_host_frame gs = {};
    gs.echo_id = 0xffffffff;
    gs.can_id = msg->id;
    gs.can_dlc = msg->dlc;
    gs.data32[0] = msg->data32[0];
    gs.data32[1] = msg->data32[1];
    return usb_send_bulk_in(&gs, sizeof(gs));
}

// Arguments: none. Sends frames from canhw_queue to the host in order. When
// the queue is empty usb_send_busy is cleared; when USB is busy it is set
// and the function returns so the send is retried later.
// Send any pending hw frames to host
static void
drain_canhw_queue(void)
{
    uint32_t pull_pos = UsbCan.canhw_pull_pos;
    for (;;) {
        uint32_t push_pos = readl(&UsbCan.canhw_push_pos);
        if (push_pos == pull_pos) {
            // No more data to send
            UsbCan.usb_send_busy = 0;
            return;
        }
        uint32_t pos = pull_pos % ARRAY_SIZE(UsbCan.canhw_queue);
        int ret = send_frame(&UsbCan.canhw_queue[pos]);
        if (ret < 0) {
            // USB is busy - retry later
            UsbCan.usb_send_busy = 1;
            return;
        }
        UsbCan.canhw_pull_pos = pull_pos = pull_pos + 1;
    }
}

// Arguments: none. Reads gs_host_frames from the bulk-out endpoint into
// host_frames until the ring is full or no more data is ready.
// Fill local queue with any USB messages sent from host
static void
fill_usb_host_queue(void)
{
    uint32_t pull_pos = UsbCan.host_pull_pos, push_pos = UsbCan.host_push_pos;
    for (;;) {
        if (push_pos - pull_pos >= ARRAY_SIZE(UsbCan.host_frames))
            // No more space in queue
            break;
        uint32_t pushp = push_pos % ARRAY_SIZE(UsbCan.host_frames);
        struct gs_host_frame *gs = &UsbCan.host_frames[pushp];
        int ret = usb_read_bulk_out(gs, sizeof(*gs));
        if (ret <= 0)
            // No more messages ready
            break;
        UsbCan.host_push_pos = push_pos = push_pos + 1;
    }
}

// Task (DECL_TASK below) bridging USB and CAN. Steps: send queued hardware
// frames to the host; read new host frames; then for each host frame
// deliver it to the local canserial code (HS_TX_LOCAL) and/or the CAN
// hardware (HS_TX_HW), and echo it back to the host (HS_TX_ECHO).
// Frames to CANBUS_ID_ADMIN go to both hardware and local; frames to the
// assigned id go only to local; others go only to hardware. Finally wakes
// the local transmit task if a local send is waiting and USB is not busy.
void
usbcan_task(void)
{
    if (!sched_check_wake(&UsbCan.wake))
        return;

    // Send any pending hw frames to host
    drain_canhw_queue();

    // Fill local queue with any USB messages arriving from host
    fill_usb_host_queue();

    // Route messages received from host
    uint32_t pull_pos = UsbCan.host_pull_pos, push_pos = UsbCan.host_push_pos;
    uint32_t pullp = pull_pos % ARRAY_SIZE(UsbCan.host_frames);
    struct gs_host_frame *gs = &UsbCan.host_frames[pullp];
    for (;;) {
        // See if previous host frame needs to be transmitted
        uint_fast8_t host_status = UsbCan.host_status;
        if (host_status & (HS_TX_HW | HS_TX_LOCAL)) {
            struct canbus_msg msg;
            msg.id = gs->can_id;
            msg.dlc = gs->can_dlc;
            msg.data32[0] = gs->data32[0];
            msg.data32[1] = gs->data32[1];
            if (host_status & HS_TX_LOCAL) {
                canserial_process_data(&msg);
                UsbCan.host_status = host_status = host_status & ~HS_TX_LOCAL;
            }
            if (host_status & HS_TX_HW) {
                int ret = canhw_send(&msg);
                if (ret < 0)
                    break;
                UsbCan.host_status = host_status = host_status & ~HS_TX_HW;
            }
        }

        // Send any previous echo frames
        if (host_status) {
            if (UsbCan.notify_local || UsbCan.usb_send_busy)
                // Don't send echo frame until other traffic is sent
                break;
            int ret = usb_send_bulk_in(gs, sizeof(*gs));
            if (ret < 0)
                return;
            UsbCan.host_status = 0;
            UsbCan.host_pull_pos = pull_pos = pull_pos + 1;
        }

        // Process next frame from host
        if (pull_pos == push_pos)
            // No frame available - no more work to be done
            break;
        gs = &UsbCan.host_frames[pull_pos % ARRAY_SIZE(UsbCan.host_frames)];
        uint32_t id = gs->can_id;
        UsbCan.host_status = HS_TX_ECHO | HS_TX_HW;
        if (id == CANBUS_ID_ADMIN)
            UsbCan.host_status = HS_TX_ECHO | HS_TX_HW | HS_TX_LOCAL;
        else if (UsbCan.assigned_id && UsbCan.assigned_id == id)
            UsbCan.host_status = HS_TX_ECHO | HS_TX_LOCAL;
    }

    // Wake up local message response handling (if usb is not busy)
    if (UsbCan.notify_local && !UsbCan.usb_send_busy)
        canserial_notify_tx();
}
DECL_TASK(usbcan_task);

// Transmit a frame for the local canserial code to the host over USB.
// Argument: msg - the frame. Returns msg->dlc on success, or -1 if USB is
// busy (notify_local is set so the caller is woken to retry).
int
canbus_send(struct canbus_msg *msg)
{
    if (UsbCan.usb_send_busy)
        goto retry_later;
    int ret = send_frame(msg);
    if (ret < 0)
        goto retry_later;
    if (UsbCan.notify_local && UsbCan.host_status)
        canbus_notify_tx();
    UsbCan.notify_local = 0;
    return msg->dlc;
retry_later:
    UsbCan.notify_local = 1;
    return -1;
}

// Record the id assigned to this node; frames to it are routed locally.
void
canbus_set_filter(uint32_t id)
{
    UsbCan.assigned_id = id;
}

// Bulk-out endpoint notification from the USB driver: wake usbcan_task.
void
usb_notify_bulk_out(void)
{
    canbus_notify_tx();
}

// Bulk-in endpoint notification from the USB driver: wake usbcan_task.
void
usb_notify_bulk_in(void)
{
    canbus_notify_tx();
}


/****************************************************************
 * USB descriptors
 ****************************************************************/

// Helpers to build string descriptor text: CONCAT pastes a u prefix onto
// the config macro values to make UTF-16 string literals
#define CONCAT1(a, b) a ## b
#define CONCAT(a, b) CONCAT1(a, b)
#define USB_STR_MANUFACTURER u"Klipper"
#define USB_STR_PRODUCT CONCAT(u,CONFIG_MCU)
#define USB_STR_SERIAL CONCAT(u,CONFIG_USB_SERIAL_NUMBER)

// String descriptors (ids used in the device descriptor and requests)
// String descriptors
enum {
    USB_STR_ID_MANUFACTURER = 1, USB_STR_ID_PRODUCT, USB_STR_ID_SERIAL,
};

// Size of the language id descriptor (header of 2 bytes plus its data)
#define SIZE_cdc_string_langids (sizeof(cdc_string_langids) + 2)

// String descriptor listing the supported language (US English)
static const struct usb_string_descriptor cdc_string_langids PROGMEM = {
    .bLength = SIZE_cdc_string_langids,
    .bDescriptorType = USB_DT_STRING,
    .data = { cpu_to_le16(USB_LANGID_ENGLISH_US) },
};

// Total size of the manufacturer, product and serial string descriptors:
// the structure size plus the literal's size minus 2
#define SIZE_cdc_string_manufacturer \
    (sizeof(cdc_string_manufacturer) + sizeof(USB_STR_MANUFACTURER) - 2)

static const struct usb_string_descriptor cdc_string_manufacturer PROGMEM = {
    .bLength = SIZE_cdc_string_manufacturer,
    .bDescriptorType = USB_DT_STRING,
    .data = USB_STR_MANUFACTURER,
};

#define SIZE_cdc_string_product \
    (sizeof(cdc_string_product) + sizeof(USB_STR_PRODUCT) - 2)

static const struct usb_string_descriptor cdc_string_product PROGMEM = {
    .bLength = SIZE_cdc_string_product,
    .bDescriptorType = USB_DT_STRING,
    .data = USB_STR_PRODUCT,
};

#define SIZE_cdc_string_serial \
    (sizeof(cdc_string_serial) + sizeof(USB_STR_SERIAL) - 2)

static const struct usb_string_descriptor cdc_string_serial PROGMEM = {
    .bLength = SIZE_cdc_string_serial,
    .bDescriptorType = USB_DT_STRING,
    .data = USB_STR_SERIAL,
};

// Device descriptor: USB 2.00, vendor/product id of the gs_usb adapter,
// string ids for manufacturer, product and serial, one configuration
// Device descriptor
static const struct usb_device_descriptor gs_device_descriptor PROGMEM = {
    .bLength = sizeof(gs_device_descriptor),
    .bDescriptorType = USB_DT_DEVICE,
    .bcdUSB = cpu_to_le16(0x0200),
    .bMaxPacketSize0 = USB_CDC_EP0_SIZE,
    .idVendor = cpu_to_le16(USB_GSUSB_1_VENDOR_ID),
    .idProduct = cpu_to_le16(USB_GSUSB_1_PRODUCT_ID),
    .iManufacturer = USB_STR_ID_MANUFACTURER,
    .iProduct = USB_STR_ID_PRODUCT,
    .iSerialNumber = USB_STR_ID_SERIAL,
    .bNumConfigurations = 1,
};

// Config descriptor: one configuration with one interface (vendor
// specific class 255) and two bulk endpoints, bulk-out then bulk-in
// Config descriptor
static const struct config_s {
    struct usb_config_descriptor config;
    struct usb_interface_descriptor iface0;
    struct usb_endpoint_descriptor ep1;
    struct usb_endpoint_descriptor ep2;
} PACKED gs_config_descriptor PROGMEM = {
    .config = {
        .bLength = sizeof(gs_config_descriptor.config),
        .bDescriptorType = USB_DT_CONFIG,
        .wTotalLength = cpu_to_le16(sizeof(gs_config_descriptor)),
        .bNumInterfaces = 1,
        .bConfigurationValue = 1,
        .bmAttributes = 0xC0,
        .bMaxPower = 50,
    },
    .iface0 = {
        .bLength = sizeof(gs_config_descriptor.iface0),
        .bDescriptorType = USB_DT_INTERFACE,
        .bInterfaceNumber = 0,
        .bNumEndpoints = 2,
        .bInterfaceClass = 255,
        .bInterfaceSubClass = 255,
        .bInterfaceProtocol = 255,
    },
    .ep1 = {
        .bLength = sizeof(gs_config_descriptor.ep1),
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = USB_CDC_EP_BULK_OUT,
        .bmAttributes = USB_ENDPOINT_XFER_BULK,
        .wMaxPacketSize = cpu_to_le16(USB_CDC_EP_BULK_OUT_SIZE),
    },
    .ep2 = {
        .bLength = sizeof(gs_config_descriptor.ep2),
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = USB_CDC_EP_BULK_IN | USB_DIR_IN,
        .bmAttributes = USB_ENDPOINT_XFER_BULK,
        .wMaxPacketSize = cpu_to_le16(USB_CDC_EP_BULK_IN_SIZE),
    },
};

// List of available descriptors: each entry gives the request wValue and
// wIndex that select it, the descriptor address and its size. The serial
// string entry is omitted when CONFIG_USB_SERIAL_NUMBER_CHIPID is set.
// List of available descriptors
static const struct descriptor_s {
    uint_fast16_t wValue;
    uint_fast16_t wIndex;
    const void *desc;
    uint_fast8_t size;
} usb_descriptors[] PROGMEM = {
    { USB_DT_DEVICE<<8, 0x0000,
      &gs_device_descriptor, sizeof(gs_device_descriptor) },
    { USB_DT_CONFIG<<8, 0x0000,
      &gs_config_descriptor, sizeof(gs_config_descriptor) },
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
// Arguments: desc - descriptor to fill; strlen - number of characters;
// id - chip id bytes. Each character is one hex digit of the id (high
// nibble first), written as uppercase text.
// Fill in a USB serial string descriptor from a chip id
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

// State tracking of an endpoint 0 transfer: read from host, send, send from
// program memory, and send a zero-length packet at the end
// State tracking
enum {
    UX_READ = 1<<0, UX_SEND = 1<<1, UX_SEND_PROGMEM = 1<<2, UX_SEND_ZLP = 1<<3
};

// Pending endpoint 0 transfer: data pointer, remaining size and UX_* flags
// (flags of 0 means no transfer is pending)
static void *usb_xfer_data;
static uint8_t usb_xfer_size, usb_xfer_flags;

// Set the USB "stall" condition on endpoint 0 and cancel any pending
// transfer. Called when a request is invalid or a transfer fails.
// Set the USB "stall" condition
static void
usb_do_stall(void)
{
    usb_stall_ep0();
    usb_xfer_flags = 0;
}

// Transfer data on the usb endpoint 0
// Arguments: data - buffer; size - bytes remaining; flags - UX_* flags.
// Moves data in chunks of at most USB_CDC_EP0_SIZE. A finished read is
// followed by a status packet send; a send ending on a full packet with
// UX_SEND_ZLP sends a zero-length packet. When the endpoint is busy (-1)
// the state is saved in usb_xfer_* for usb_ep0_task to resume; any other
// short result stalls the endpoint. On completion usb_notify_ep0 is called.
// Transfer data on the usb endpoint 0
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

// Handle a GET_DESCRIPTOR request. Argument: req - the setup packet.
// Only device-to-host requests are accepted. The descriptor is found by
// matching wValue/wIndex in usb_descriptors (or, with
// CONFIG_USB_SERIAL_NUMBER_CHIPID, from usbserial_get_serialid for the
// serial string). The length is limited to wLength; a shorter descriptor
// requests a zero-length packet at the end. Stalls if nothing matches.
static void
usb_req_get_descriptor(struct usb_ctrlrequest *req)
{
    if (req->bRequestType != USB_DIR_IN)
        goto fail;
    void *desc = NULL;
    uint_fast8_t flags, size, i;
    for (i=0; i<ARRAY_SIZE(usb_descriptors); i++) {
        const struct descriptor_s *d = &usb_descriptors[i];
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

// Handle SET_ADDRESS: stalls unless the request fields are all zero except
// wValue, then calls usb_set_address with the new address.
static void
usb_req_set_address(struct usb_ctrlrequest *req)
{
    if (req->bRequestType || req->wIndex || req->wLength) {
        usb_do_stall();
        return;
    }
    usb_set_address(req->wValue);
}

// Handle SET_CONFIGURATION: only configuration 1 is accepted (otherwise
// stall). Calls usb_set_configure, wakes bulk in/out processing and sends
// the zero-length status reply.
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

// Storage for the host byte order word received in HOST_FORMAT
struct gs_host_config host_config;

// Handle gs_usb HOST_FORMAT: reads the host_config structure from the host.
static void
gs_breq_host_format(struct usb_ctrlrequest *req)
{
    // Like candlightfw, little-endian is always used.  Read and ignore value.
    usb_do_xfer(&host_config, sizeof(host_config), UX_READ);
}

// Reply data for DEVICE_CONFIG: software version 2, hardware version 1
static const struct gs_device_config device_config PROGMEM = {
    .sw_version = 2,
    .hw_version = 1,
};

// Handle gs_usb DEVICE_CONFIG: sends device_config to the host.
static void
gs_breq_device_config(struct usb_ctrlrequest *req)
{
    usb_do_xfer((void*)&device_config, sizeof(device_config), UX_SEND);
}

// Reply data for BT_CONST: adapter clock and bit timing limits
static const struct gs_device_bt_const bt_const PROGMEM = {
    // These are just dummy values for now
    .feature = 0,
    .fclk_can = 48000000,
    .tseg1_min = 1,
    .tseg1_max = 16,
    .tseg2_min = 1,
    .tseg2_max = 8,
    .sjw_max = 4,
    .brp_min = 1,
    .brp_max = 1024,
    .brp_inc = 1,
};

// Handle gs_usb BT_CONST: sends bt_const to the host.
static void
gs_breq_bt_const(struct usb_ctrlrequest *req)
{
    usb_do_xfer((void*)&bt_const, sizeof(bt_const), UX_SEND);
}

// Storage for the bit timing structure received from the host
struct gs_device_bittiming device_bittiming;

// Handle gs_usb BITTIMING: reads the structure into device_bittiming.
static void
gs_breq_bittiming(struct usb_ctrlrequest *req)
{
    // Bit timing is ignored for now
    usb_do_xfer(&device_bittiming, sizeof(device_bittiming), UX_READ);
}

// Storage for the mode structure received from the host
struct gs_device_mode device_mode;

// Handle gs_usb MODE: reads the structure into device_mode.
static void
gs_breq_mode(struct usb_ctrlrequest *req)
{
    // Mode is ignored for now
    usb_do_xfer(&device_mode, sizeof(device_mode), UX_READ);
}

// Read a setup packet from endpoint 0 (if one is available) and dispatch
// it by request type: standard requests (get descriptor, set address, set
// configuration) or gs_usb vendor requests. Anything else stalls.
static void
usb_state_ready(void)
{
    struct usb_ctrlrequest req;
    int_fast8_t ret = usb_read_ep0_setup(&req, sizeof(req));
    if (ret != sizeof(req))
        return;
    uint32_t req_type = req.bRequestType & USB_TYPE_MASK;
    if (req_type == USB_TYPE_STANDARD) {
        switch (req.bRequest) {
        case USB_REQ_GET_DESCRIPTOR: usb_req_get_descriptor(&req); break;
        case USB_REQ_SET_ADDRESS: usb_req_set_address(&req); break;
        case USB_REQ_SET_CONFIGURATION: usb_req_set_configuration(&req); break;
        default: usb_do_stall(); break;
        }
    } else if (req_type == USB_TYPE_VENDOR) {
        switch (req.bRequest) {
        case GS_USB_BREQ_HOST_FORMAT: gs_breq_host_format(&req); break;
        case GS_USB_BREQ_DEVICE_CONFIG: gs_breq_device_config(&req); break;
        case GS_USB_BREQ_BT_CONST: gs_breq_bt_const(&req); break;
        case GS_USB_BREQ_BITTIMING: gs_breq_bittiming(&req); break;
        case GS_USB_BREQ_MODE: gs_breq_mode(&req); break;
        default: usb_do_stall(); break;
        }
    } else {
        usb_do_stall();
    }
}

// Wake flag for the endpoint 0 task
// State tracking dispatch
static struct task_wake usb_ep0_wake;

// Wake usb_ep0_task. Called by the USB driver and when a transfer ends.
void
usb_notify_ep0(void)
{
    sched_wake_task(&usb_ep0_wake);
}

// Endpoint 0 task (DECL_TASK below): resumes a pending transfer if
// usb_xfer_flags is set, otherwise handles the next setup packet.
void
usb_ep0_task(void)
{
    if (!sched_check_wake(&usb_ep0_wake))
        return;
    if (usb_xfer_flags)
        usb_do_xfer(usb_xfer_data, usb_xfer_size, usb_xfer_flags);
    else
        usb_state_ready();
}
DECL_TASK(usb_ep0_task);

// Shutdown hook (DECL_SHUTDOWN): wake the bulk in, bulk out and endpoint 0
// processing so they run once after shutdown is entered.
void
usb_shutdown(void)
{
    usb_notify_bulk_in();
    usb_notify_bulk_out();
    usb_notify_ep0();
}
DECL_SHUTDOWN(usb_shutdown);
