/* Sugar BT Dongle v4 - configuracion TinyUSB (GPL-3.0-or-later, SugarSV11) */
#pragma once

#define CFG_TUSB_RHPORT0_MODE   OPT_MODE_DEVICE
#define CFG_TUD_ENABLED         1
#define CFG_TUSB_DEBUG          0

#define CFG_TUD_ENDPOINT0_SIZE  64

// El Bluetooth lo maneja nuestro driver propio (sugar_bth.c), no el de TinyUSB
#define CFG_TUD_BTH             0

// Puerto serie de diagnostico
#define CFG_TUD_CDC             1
#define CFG_TUD_CDC_RX_BUFSIZE  64
#define CFG_TUD_CDC_TX_BUFSIZE  1024
#define CFG_TUD_CDC_EP_BUFSIZE  64

#define CFG_TUD_MSC             0
#define CFG_TUD_HID             0
#define CFG_TUD_MIDI            0
#define CFG_TUD_VENDOR          0
#define CFG_TUD_AUDIO           0
