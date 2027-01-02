// Standard definitions for USB CDC devices
#ifndef __GENERIC_USBSTD_CDC_H
#define __GENERIC_USBSTD_CDC_H

// CDC class and ACM subclass codes
#define USB_CDC_SUBCLASS_ACM 0x02

// ACM protocol code: AT commands (V.25ter)
#define USB_CDC_ACM_PROTO_AT_V25TER 1

// CDC header functional descriptor layout
struct usb_cdc_header_descriptor {
    uint8_t bLength;
    uint8_t bDescriptorType;
    uint8_t bDescriptorSubType;
    uint16_t bcdCDC;
} PACKED;

// CDC functional descriptor subtype codes
#define USB_CDC_HEADER_TYPE 0x00
#define USB_CDC_ACM_TYPE 0x02
#define USB_CDC_UNION_TYPE 0x06

// CDC class-specific descriptor types: interface and endpoint
#define USB_CDC_CS_INTERFACE 0x24
#define USB_CDC_CS_ENDPOINT 0x25

// CDC ACM functional descriptor layout
struct usb_cdc_acm_descriptor {
    uint8_t bLength;
    uint8_t bDescriptorType;
    uint8_t bDescriptorSubType;
    uint8_t bmCapabilities;
} PACKED;

// CDC union functional descriptor layout (master and slave interface)
struct usb_cdc_union_descriptor {
    uint8_t bLength;
    uint8_t bDescriptorType;
    uint8_t bDescriptorSubType;
    uint8_t bMasterInterface0;
    uint8_t bSlaveInterface0;
} PACKED;

// CDC class requests: set and get line coding, set control line state
#define USB_CDC_REQ_SET_LINE_CODING 0x20
#define USB_CDC_REQ_GET_LINE_CODING 0x21
#define USB_CDC_REQ_SET_CONTROL_LINE_STATE 0x22

// Line coding data layout: rate, stop bit format, parity and data bits
struct usb_cdc_line_coding {
    uint32_t dwDTERate;
    uint8_t bCharFormat;
    uint8_t bParityType;
    uint8_t bDataBits;
} PACKED;

#endif // usbstd_cdc.h
