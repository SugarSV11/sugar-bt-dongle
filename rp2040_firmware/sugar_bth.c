/*
 * Sugar BT Dongle v4 - driver USB Bluetooth (HCI) con audio isocrono
 * Copyright (C) 2026 SugarSV11 - GPL-3.0-or-later
 *
 * Interfaz 0: eventos (interrupt IN), ACL (bulk IN/OUT), comandos (control)
 * Interfaz 1: audio SCO (isocrono IN/OUT), alternativas 0..5 como cualquier
 *             adaptador: Linux (btusb) elige la alternativa segun las
 *             llamadas activas.
 */
#include "tusb.h"
#include "device/usbd_pvt.h"
#include "sugar_bth.h"

#define ACL_EP_BUF   64
#define ISO_EP_ALLOC 64      // la alternativa mas grande usa 49
#define CMD_MAX      (3 + 255)
#define MAX_ALTS     8

typedef struct {
    bool     mounted;
    uint8_t  rhport;
    uint8_t  itf_num;
    uint8_t  ep_evt, ep_acl_in, ep_acl_out, ep_iso_in, ep_iso_out;
    uint16_t evt_mps, acl_in_mps;

    // Envios en curso (para el paquete vacio de cierre)
    uint16_t evt_len;
    bool     evt_zlp;
    uint16_t acl_len;
    bool     acl_zlp;

    // ACL de Linux retenido (el RP2040 todavia no lo pudo pasar al ESP32)
    uint16_t acl_out_len, acl_out_off;
    bool     acl_out_held;

    // Audio
    uint8_t              alt;
    uint16_t             iso_in_mps, iso_out_mps;
    uint8_t const       *alt_desc[MAX_ALTS];
} sbth_state_t;

static sbth_state_t S;

typedef struct {
    TUD_EPBUF_DEF(acl_out, ACL_EP_BUF);
    TUD_EPBUF_DEF(iso_out, ISO_EP_ALLOC);
    TUD_EPBUF_DEF(iso_in, ISO_EP_ALLOC);
    TUD_EPBUF_DEF(cmd, CMD_MAX + 2);
} sbth_epbuf_t;

CFG_TUD_MEM_SECTION static sbth_epbuf_t B;

//--------------------------------------------------------------------+
// API para main.c
//--------------------------------------------------------------------+
bool sbth_ready(void) { return S.mounted; }
uint8_t sbth_sco_alt(void) { return S.alt; }

bool sbth_evt_send(const uint8_t *evt, uint16_t len) {
    if (!S.mounted || usbd_edpt_busy(S.rhport, S.ep_evt)) return false;
    S.evt_len = len;
    S.evt_zlp = false;
    return usbd_edpt_xfer(S.rhport, S.ep_evt, (uint8_t *)evt, len);
}

bool sbth_acl_send(const uint8_t *acl, uint16_t len) {
    if (!S.mounted || usbd_edpt_busy(S.rhport, S.ep_acl_in)) return false;
    S.acl_len = len;
    S.acl_zlp = false;
    return usbd_edpt_xfer(S.rhport, S.ep_acl_in, (uint8_t *)acl, len);
}

static void acl_out_process(void) {
    while (S.acl_out_off < S.acl_out_len) {
        uint16_t used = sbth_acl_out_cb(B.acl_out + S.acl_out_off, S.acl_out_len - S.acl_out_off);
        if (used == 0) {
            S.acl_out_held = true;   // no re-armar: Linux recibe NAK y espera
            return;
        }
        S.acl_out_off += used;
    }
    S.acl_out_held = false;
    usbd_edpt_xfer(S.rhport, S.ep_acl_out, B.acl_out, ACL_EP_BUF);
}

void sbth_poll(void) {
    if (S.mounted && S.acl_out_held) acl_out_process();
}

static void iso_in_next(void) {
    uint16_t n = sbth_sco_in_fill_cb(B.iso_in, S.iso_in_mps);
    usbd_edpt_xfer(S.rhport, S.ep_iso_in, B.iso_in, n);
}

//--------------------------------------------------------------------+
// Cambio de alternativa del interfaz de audio
//--------------------------------------------------------------------+
static bool set_alt(uint8_t alt) {
    TU_VERIFY(alt < MAX_ALTS && S.alt_desc[alt]);

    S.alt = alt;
    S.iso_in_mps = 0;
    S.iso_out_mps = 0;

    tusb_desc_interface_t const *itf = (tusb_desc_interface_t const *)S.alt_desc[alt];
    uint8_t const *p = tu_desc_next(itf);
    for (uint8_t found = 0; found < itf->bNumEndpoints; p = tu_desc_next(p)) {
        if (tu_desc_type(p) != TUSB_DESC_ENDPOINT) continue;
        found++;
        tusb_desc_endpoint_t const *ep = (tusb_desc_endpoint_t const *)p;
        uint16_t mps = tu_edpt_packet_size(ep);
        if (mps == 0) continue;   // alternativa 0: sin audio
        TU_ASSERT(usbd_edpt_iso_activate(S.rhport, ep));
        if (tu_edpt_dir(ep->bEndpointAddress) == TUSB_DIR_IN) S.iso_in_mps = mps;
        else                                                  S.iso_out_mps = mps;
    }

    sbth_sco_alt_cb(alt);

    // Cada transferencia isocrona = exactamente un frame de 1 ms
    if (S.iso_out_mps) usbd_edpt_xfer(S.rhport, S.ep_iso_out, B.iso_out, S.iso_out_mps);
    if (S.iso_in_mps)  iso_in_next();
    return true;
}

//--------------------------------------------------------------------+
// Driver TinyUSB
//--------------------------------------------------------------------+
static void sbth_init(void) { tu_memclr(&S, sizeof(S)); }
static bool sbth_deinit(void) { return true; }

static void sbth_reset(uint8_t rhport) {
    (void)rhport;
    tu_memclr(&S, sizeof(S));
    sbth_sco_alt_cb(0);
}

static bool is_bt_itf(tusb_desc_interface_t const *itf) {
    return itf->bInterfaceClass == TUSB_CLASS_WIRELESS_CONTROLLER &&
           itf->bInterfaceSubClass == 0x01 && itf->bInterfaceProtocol == 0x01;
}

static uint16_t sbth_open(uint8_t rhport, tusb_desc_interface_t const *itf, uint16_t max_len) {
    TU_VERIFY(is_bt_itf(itf) && itf->bAlternateSetting == 0 && itf->bNumEndpoints == 3, 0);

    uint8_t const *start = (uint8_t const *)itf;
    uint8_t const *end   = start + max_len;
    uint8_t const *p     = tu_desc_next(itf);

    tu_memclr(&S, sizeof(S));
    S.rhport  = rhport;
    S.itf_num = itf->bInterfaceNumber;

    // Interfaz 0: eventos + ACL
    for (uint8_t found = 0; found < 3 && p < end; p = tu_desc_next(p)) {
        if (tu_desc_type(p) != TUSB_DESC_ENDPOINT) continue;
        found++;
        tusb_desc_endpoint_t const *ep = (tusb_desc_endpoint_t const *)p;
        TU_ASSERT(usbd_edpt_open(rhport, ep), 0);
        uint16_t mps = tu_edpt_packet_size(ep);
        if (ep->bmAttributes.xfer == TUSB_XFER_INTERRUPT) {
            S.ep_evt = ep->bEndpointAddress;
            S.evt_mps = mps;
        } else if (tu_edpt_dir(ep->bEndpointAddress) == TUSB_DIR_IN) {
            S.ep_acl_in = ep->bEndpointAddress;
            S.acl_in_mps = mps;
        } else {
            S.ep_acl_out = ep->bEndpointAddress;
        }
    }

    // Interfaz 1: todas las alternativas de audio
    while (p < end && tu_desc_type(p) == TUSB_DESC_INTERFACE) {
        tusb_desc_interface_t const *alt = (tusb_desc_interface_t const *)p;
        if (alt->bInterfaceNumber != S.itf_num + 1 || !is_bt_itf(alt)) break;
        if (alt->bAlternateSetting < MAX_ALTS) S.alt_desc[alt->bAlternateSetting] = p;
        p = tu_desc_next(p);
        for (uint8_t found = 0; found < alt->bNumEndpoints && p < end; p = tu_desc_next(p)) {
            if (tu_desc_type(p) != TUSB_DESC_ENDPOINT) continue;
            found++;
            tusb_desc_endpoint_t const *ep = (tusb_desc_endpoint_t const *)p;
            if (tu_edpt_dir(ep->bEndpointAddress) == TUSB_DIR_IN) S.ep_iso_in = ep->bEndpointAddress;
            else                                                  S.ep_iso_out = ep->bEndpointAddress;
        }
    }

    if (S.ep_iso_in)  TU_ASSERT(usbd_edpt_iso_alloc(rhport, S.ep_iso_in, ISO_EP_ALLOC), 0);
    if (S.ep_iso_out) TU_ASSERT(usbd_edpt_iso_alloc(rhport, S.ep_iso_out, ISO_EP_ALLOC), 0);

    S.mounted = true;
    TU_ASSERT(usbd_edpt_xfer(rhport, S.ep_acl_out, B.acl_out, ACL_EP_BUF), 0);

    return (uint16_t)(p - start);
}

static bool sbth_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req) {
    // SET/GET_INTERFACE (Linux eligiendo ancho de banda de audio)
    if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_STANDARD &&
        req->bmRequestType_bit.recipient == TUSB_REQ_RCPT_INTERFACE) {
        uint8_t const itf = tu_u16_low(req->wIndex);

        if (req->bRequest == TUSB_REQ_SET_INTERFACE) {
            if (stage == CONTROL_STAGE_SETUP) {
                if (itf == S.itf_num + 1) TU_VERIFY(set_alt(tu_u16_low(req->wValue)));
                else                      TU_VERIFY(req->wValue == 0);
                return tud_control_status(rhport, req);
            }
            return true;
        }
        if (req->bRequest == TUSB_REQ_GET_INTERFACE) {
            if (stage == CONTROL_STAGE_SETUP) {
                static uint8_t cur;
                cur = (itf == S.itf_num + 1) ? S.alt : 0;
                return tud_control_xfer(rhport, req, &cur, 1);
            }
            return true;
        }
        return false;
    }

    // Comando HCI: peticion de clase al dispositivo o al interfaz 0
    if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_CLASS &&
        req->bmRequestType_bit.direction == TUSB_DIR_OUT) {
        if (stage == CONTROL_STAGE_SETUP) {
            TU_VERIFY(req->wLength >= 3 && req->wLength <= CMD_MAX);
            return tud_control_xfer(rhport, req, B.cmd, req->wLength);
        }
        if (stage == CONTROL_STAGE_DATA) sbth_hci_cmd_cb(B.cmd, req->wLength);
        return true;
    }

    return false;
}

static bool sbth_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t n) {
    (void)rhport;

    if (ep_addr == S.ep_acl_out) {
        S.acl_out_len = (uint16_t)n;
        S.acl_out_off = 0;
        acl_out_process();
    } else if (ep_addr == S.ep_iso_out) {
        if (S.alt && n && result == XFER_RESULT_SUCCESS) sbth_sco_out_cb(B.iso_out, (uint16_t)n);
        if (S.iso_out_mps) usbd_edpt_xfer(S.rhport, S.ep_iso_out, B.iso_out, S.iso_out_mps);
    } else if (ep_addr == S.ep_iso_in) {
        if (S.iso_in_mps) iso_in_next();
    } else if (ep_addr == S.ep_evt) {
        // Evento de largo multiplo de 16: cerrarlo con un paquete vacio
        if (!S.evt_zlp && S.evt_len && (S.evt_len % S.evt_mps) == 0 && result == XFER_RESULT_SUCCESS) {
            S.evt_zlp = true;
            usbd_edpt_xfer(S.rhport, S.ep_evt, NULL, 0);
        } else {
            sbth_evt_sent_cb();
        }
    } else if (ep_addr == S.ep_acl_in) {
        if (!S.acl_zlp && S.acl_len && (S.acl_len % S.acl_in_mps) == 0 && result == XFER_RESULT_SUCCESS) {
            S.acl_zlp = true;
            usbd_edpt_xfer(S.rhport, S.ep_acl_in, NULL, 0);
        } else {
            sbth_acl_sent_cb();
        }
    }
    return true;
}

static usbd_class_driver_t const sbth_driver = {
    .name            = "SUGAR-BTH",
    .init            = sbth_init,
    .deinit          = sbth_deinit,
    .reset           = sbth_reset,
    .open            = sbth_open,
    .control_xfer_cb = sbth_control_xfer_cb,
    .xfer_cb         = sbth_xfer_cb,
    .sof             = NULL,
};

usbd_class_driver_t const *usbd_app_driver_get_cb(uint8_t *driver_count) {
    *driver_count = 1;
    return &sbth_driver;
}
