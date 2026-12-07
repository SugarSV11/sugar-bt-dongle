/*
 * Sugar BT Dongle v4 - descriptores USB
 * Copyright (C) 2026 SugarSV11 - GPL-3.0-or-later
 *
 * Interfaz 0+1: adaptador Bluetooth estandar (btusb), con audio isocrono
 * Interfaz 2+3: puerto serie de diagnostico (/dev/ttyACM*)
 */
#include <string.h>
#include "tusb.h"
#include "pico/unique_id.h"

#define USB_VID 0x1209   // pid.codes
#define USB_PID 0x5B7E

enum { ITF_BT = 0, ITF_BT_ISO, ITF_CDC, ITF_CDC_DATA, ITF_TOTAL };

#define EP_EVT       0x81
#define EP_ACL_IN    0x82
#define EP_ACL_OUT   0x02
#define EP_ISO_IN    0x83
#define EP_ISO_OUT   0x03
#define EP_CDC_NOTIF 0x84
#define EP_CDC_OUT   0x05
#define EP_CDC_IN    0x85

enum { STR_LANG = 0, STR_MANUF, STR_PRODUCT, STR_SERIAL, STR_BT, STR_CDC };

static tusb_desc_device_t const desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,
    .bDeviceClass       = TUSB_CLASS_MISC,      // compuesto con IAD
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0400,
    .iManufacturer      = STR_MANUF,
    .iProduct           = STR_PRODUCT,
    .iSerialNumber      = STR_SERIAL,
    .bNumConfigurations = 1,
};

uint8_t const *tud_descriptor_device_cb(void) { return (uint8_t const *)&desc_device; }

// Una alternativa del interfaz de audio (mismos tamanos que los adaptadores normales)
#define ISO_ALT(_alt, _mps) \
    9, TUSB_DESC_INTERFACE, ITF_BT_ISO, _alt, 2, TUSB_CLASS_WIRELESS_CONTROLLER, 0x01, 0x01, 0, \
    7, TUSB_DESC_ENDPOINT, EP_ISO_IN,  TUSB_XFER_ISOCHRONOUS, U16_TO_U8S_LE(_mps), 1, \
    7, TUSB_DESC_ENDPOINT, EP_ISO_OUT, TUSB_XFER_ISOCHRONOUS, U16_TO_U8S_LE(_mps), 1

#define ISO_ALT_COUNT 6
#define BT_DESC_LEN   (8 + 9 + 7 + 7 + 7 + ISO_ALT_COUNT * (9 + 7 + 7))
#define CONFIG_LEN    (TUD_CONFIG_DESC_LEN + BT_DESC_LEN + TUD_CDC_DESC_LEN)

static uint8_t const desc_config[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_TOTAL, 0, CONFIG_LEN, 0x00, 500),

    // --- Bluetooth ---
    8, TUSB_DESC_INTERFACE_ASSOCIATION, ITF_BT, 2, TUSB_CLASS_WIRELESS_CONTROLLER, 0x01, 0x01, 0,
    9, TUSB_DESC_INTERFACE, ITF_BT, 0, 3, TUSB_CLASS_WIRELESS_CONTROLLER, 0x01, 0x01, STR_BT,
    7, TUSB_DESC_ENDPOINT, EP_EVT,     TUSB_XFER_INTERRUPT, U16_TO_U8S_LE(16), 1,
    7, TUSB_DESC_ENDPOINT, EP_ACL_IN,  TUSB_XFER_BULK,      U16_TO_U8S_LE(64), 0,
    7, TUSB_DESC_ENDPOINT, EP_ACL_OUT, TUSB_XFER_BULK,      U16_TO_U8S_LE(64), 0,
    ISO_ALT(0, 0),
    ISO_ALT(1, 9),
    ISO_ALT(2, 17),
    ISO_ALT(3, 25),
    ISO_ALT(4, 33),
    ISO_ALT(5, 49),

    // --- Diagnostico ---
    TUD_CDC_DESCRIPTOR(ITF_CDC, STR_CDC, EP_CDC_NOTIF, 8, EP_CDC_OUT, EP_CDC_IN, 64),
};

_Static_assert(sizeof(desc_config) == CONFIG_LEN, "largo del descriptor");

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return desc_config;
}

static char const *const strings[] = {
    [STR_MANUF]   = "SugarSV11",
    [STR_PRODUCT] = "Sugar BT Dongle v4",
    [STR_SERIAL]  = NULL,   // id unico del flash
    [STR_BT]      = "Sugar BT (radio ESP32)",
    [STR_CDC]     = "Sugar BT diagnostico",
};

static uint16_t desc_str[40];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    size_t n;

    if (index == STR_LANG) {
        desc_str[1] = 0x0409;
        n = 1;
    } else {
        char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
        char const *s;
        if (index == STR_SERIAL) {
            pico_get_unique_board_id_string(serial, sizeof(serial));
            s = serial;
        } else {
            if (index >= TU_ARRAY_SIZE(strings) || !strings[index]) return NULL;
            s = strings[index];
        }
        n = strlen(s);
        if (n > TU_ARRAY_SIZE(desc_str) - 1) n = TU_ARRAY_SIZE(desc_str) - 1;
        for (size_t i = 0; i < n; i++) desc_str[1 + i] = (uint8_t)s[i];
    }

    desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return desc_str;
}
