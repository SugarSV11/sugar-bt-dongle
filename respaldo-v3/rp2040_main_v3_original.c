/*
 * Sugar BT Dongle v3 — RP2040-Zero
 * Puente USB (Bluetooth HCI / btusb) <-> UART H4 (ESP32) + serial de diagnostico
 *
 *   Linux (BlueZ) --USB--> RP2040 --UART H4--> ESP32 (controller BT)
 *
 * Con UN SOLO USB la PC ve dos cosas:
 *   - El adaptador Bluetooth (hci0)
 *   - Un puerto serial /dev/ttyACM* con el diagnostico del RP2040 Y del ESP32
 *     (el ESP32 manda sus mensajes por los mismos cables, como eventos HCI
 *     de fabricante 0xFF con la marca "SG"; el RP2040 los saca de ahi y los
 *     manda al serial en vez de a Linux).
 *
 * LED de estado (WS2812 en GP16):
 *   azul parpadeando   -> arrancando / buscando al ESP32
 *   verde fijo         -> todo bien
 *   amarillo fijo      -> funciona, pero sin CTS (revisa GP2 <- D19)
 *   rojo parpadeando   -> el ESP32 no responde
 *
 * Pines RP2040-Zero (UART0 @ 921600):
 *   GP0 TX  -> ESP32 D18 (RX)
 *   GP1 RX  <- ESP32 D5  (TX)
 *   GP2 CTS <- ESP32 D19 (RTS)
 *   GP3 RTS -> ESP32 D23 (CTS)
 *   GP4     -> ESP32 EN  (reset del ESP32 al arrancar)
 *   5V      -> ESP32 VIN
 *   GND     -> ESP32 GND
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "hardware/pio.h"
#include "tusb.h"
#include "ws2812.pio.h"

//--------------------------------------------------------------------+
// Configuracion
//--------------------------------------------------------------------+
#define HCI_UART           uart0
#define HCI_UART_IRQ       UART0_IRQ
#define HCI_BAUD           921600

#define PIN_HCI_TX         0
#define PIN_HCI_RX         1
#define PIN_HCI_CTS        2
#define PIN_HCI_RTS        3

#define USE_ESP_EN_RESET   1      // 0 si no cableaste GP4 -> EN
#define PIN_ESP_EN         4
#define ESP_BOOT_WAIT_MS   1500   // tiempo para que el ESP32 arranque el controller

#define SELFTEST_TRIES     12     // ~6 s buscando al ESP32 antes de rendirse
#define LINK_TIMEOUT_MS    2000   // sin respuesta del ESP32 = link caido
#define CTS_STALL_MS       1500   // CTS bloqueado tanto tiempo = desactivar CTS
#define CTS_RECOVER_MS     3000   // CTS estable tanto tiempo = reactivarlo
#define STATS_EVERY_MS     5000

#define PIN_LED            16
#define LED_ORDER_RGB      0      // 1 si en tu placa los colores salen cambiados
#define LED_BRIGHT         24

// Tipos de paquete H4
#define H4_CMD             0x01
#define H4_ACL             0x02
#define H4_SCO             0x03
#define H4_EVT             0x04

// Evento de fabricante con diagnostico del ESP32: 04 FF len 'S' 'G' texto...
#define EVT_VENDOR         0xFF
#define DIAG_MAGIC0        'S'
#define DIAG_MAGIC1        'G'

// Tamanos (el ESP32 usa ACL de hasta 1021 bytes)
#define EVT_MAX            (2 + 255)
#define ACL_MAX            (4 + 1024)
#define EVT_SLOTS          16
#define ACL_SLOTS          8

#define RX_RING_SIZE       8192   // potencia de 2
#define TX_RING_SIZE       16384  // potencia de 2
#define LOG_RING_SIZE      8192   // potencia de 2

static inline uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

//--------------------------------------------------------------------+
// Estado global
//--------------------------------------------------------------------+
static bool     boot_done;
static bool     link_ok;
static bool     cts_fallback;
static uint32_t cmd_pending_since;   // 0 = nada pendiente
static uint16_t cmd_pending_opcode;
static uint32_t cts_blocked_since;
static uint32_t cts_good_since;

// Estadisticas
static uint32_t st_cmds, st_acl_out, st_evts_in, st_acl_in, st_diag_msgs, st_link_lost, st_cts_events;

//--------------------------------------------------------------------+
// Log de diagnostico -> serial USB (CDC)
//--------------------------------------------------------------------+
static char     log_ring[LOG_RING_SIZE];
static uint32_t log_head, log_tail;

static void log_put(const char *s, size_t n) {
    for (size_t i = 0; i < n; i++) {
        uint32_t next = (log_head + 1) & (LOG_RING_SIZE - 1);
        if (next == log_tail) log_tail = (log_tail + 1) & (LOG_RING_SIZE - 1);  // tirar lo mas viejo
        log_ring[log_head] = s[i];
        log_head = next;
    }
}

static void log_line(const char *src, const char *text, size_t text_len) {
    char pre[32];
    uint32_t t = now_ms();
    int n = snprintf(pre, sizeof(pre), "[%4lu.%03lu] %s ",
                     (unsigned long)(t / 1000), (unsigned long)(t % 1000), src);
    log_put(pre, (size_t)n);
    log_put(text, text_len);
    log_put("\r\n", 2);
}

static void dlog(const char *fmt, ...) {
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
    log_line("[RP2040]", buf, (size_t)n);
}

static void log_flush_cdc(void) {
    if (!tud_cdc_connected()) return;   // se guarda hasta que alguien abra el puerto
    uint32_t avail = tud_cdc_write_available();
    bool wrote = false;
    while (avail && log_head != log_tail) {
        uint32_t chunk = (log_head > log_tail) ? (log_head - log_tail) : (LOG_RING_SIZE - log_tail);
        if (chunk > avail) chunk = avail;
        uint32_t w = tud_cdc_write(&log_ring[log_tail], chunk);
        if (w == 0) break;
        log_tail = (log_tail + w) & (LOG_RING_SIZE - 1);
        avail -= w;
        wrote = true;
    }
    if (wrote) tud_cdc_write_flush();
}

// Lo que se escriba al serial se ignora (solo es de lectura)
void tud_cdc_rx_cb(uint8_t itf) {
    (void)itf;
    uint8_t junk[64];
    while (tud_cdc_available()) tud_cdc_read(junk, sizeof(junk));
}

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts) {
    (void)itf; (void)rts;
    if (dtr) dlog("Puerto de diagnostico abierto. Hola Sugar!");
}

//--------------------------------------------------------------------+
// LED WS2812
//--------------------------------------------------------------------+
typedef enum { LED_BOOT, LED_OK, LED_OK_NOCTS, LED_FAIL } led_state_t;

static PIO  led_pio = pio0;
static uint led_sm;

static void led_put(uint8_t r, uint8_t g, uint8_t b) {
#if LED_ORDER_RGB
    uint32_t v = ((uint32_t)r << 24) | ((uint32_t)g << 16) | ((uint32_t)b << 8);
#else
    uint32_t v = ((uint32_t)g << 24) | ((uint32_t)r << 16) | ((uint32_t)b << 8);
#endif
    pio_sm_put_blocking(led_pio, led_sm, v);
}

static void led_init(void) {
    uint offset = pio_add_program(led_pio, &ws2812_program);
    led_sm = pio_claim_unused_sm(led_pio, true);
    ws2812_program_init(led_pio, led_sm, offset, PIN_LED, 800000);
    led_put(0, 0, 0);
}

static led_state_t led_current_state(void) {
    if (!boot_done) return LED_BOOT;
    if (!link_ok)   return LED_FAIL;
    return cts_fallback ? LED_OK_NOCTS : LED_OK;
}

static void led_update(void) {
    static uint32_t last_toggle;
    static int      last_state = -1;
    static bool     on;

    led_state_t st  = led_current_state();
    uint32_t    now = now_ms();
    uint32_t period = (st == LED_FAIL) ? 150 : (st == LED_BOOT) ? 400 : 0;

    if ((int)st != last_state) {
        static const char *names[] = { "azul (arrancando)", "VERDE (todo bien)",
                                       "AMARILLO (sin CTS)", "ROJO (ESP32 no responde)" };
        if (last_state != -1) dlog("LED -> %s", names[st]);
    }

    if (period == 0) {
        if ((int)st != last_state) {
            last_state = (int)st;
            if (st == LED_OK) led_put(0, LED_BRIGHT, 0);
            else              led_put(LED_BRIGHT, LED_BRIGHT, 0);
        }
        return;
    }

    if ((int)st != last_state || now - last_toggle >= period) {
        last_state  = (int)st;
        last_toggle = now;
        on = !on;
        if (!on)                 led_put(0, 0, 0);
        else if (st == LED_FAIL) led_put(LED_BRIGHT, 0, 0);
        else                     led_put(0, 0, LED_BRIGHT);
    }
}

static void sleep_with_led(uint32_t ms) {
    uint32_t t0 = now_ms();
    while (now_ms() - t0 < ms) {
        led_update();
        sleep_ms(5);
    }
}

//--------------------------------------------------------------------+
// Ring buffers UART
//--------------------------------------------------------------------+
static uint8_t           rx_ring[RX_RING_SIZE];
static volatile uint32_t rx_head, rx_tail;
static volatile bool     rx_irq_paused;

static uint8_t           tx_ring[TX_RING_SIZE];
static volatile uint32_t tx_head, tx_tail;

static inline uint32_t rx_count(void) { return (rx_head - rx_tail) & (RX_RING_SIZE - 1); }
static inline uint32_t tx_count(void) { return (tx_head - tx_tail) & (TX_RING_SIZE - 1); }
static inline uint32_t tx_free(void)  { return (TX_RING_SIZE - 1) - tx_count(); }

// IRQ: vacia la FIFO de la UART al ring. Si el ring se llena, se pausa la IRQ;
// la FIFO se llena, RTS sube y el ESP32 espera (backpressure por hardware).
static void on_uart_irq(void) {
    while (uart_is_readable(HCI_UART)) {
        uint32_t next = (rx_head + 1) & (RX_RING_SIZE - 1);
        if (next == rx_tail) {
            uart_set_irq_enables(HCI_UART, false, false);
            rx_irq_paused = true;
            return;
        }
        rx_ring[rx_head] = (uint8_t)uart_get_hw(HCI_UART)->dr;
        rx_head = next;
    }
}

static void rx_resume_if_needed(void) {
    if (rx_irq_paused && rx_count() < RX_RING_SIZE / 2) {
        rx_irq_paused = false;
        uart_set_irq_enables(HCI_UART, true, false);
    }
}

static void rx_flush(void) {
    uint32_t irq = save_and_disable_interrupts();
    rx_tail = rx_head;
    restore_interrupts(irq);
}

static void tx_drain(void) {
    while (tx_count() && uart_is_writable(HCI_UART)) {
        uart_get_hw(HCI_UART)->dr = tx_ring[tx_tail];
        tx_tail = (tx_tail + 1) & (TX_RING_SIZE - 1);
    }
}

static void tx_push(const uint8_t *data, uint32_t len) {
    while (len--) {
        uint32_t t0 = now_ms();
        while (tx_free() == 0) {
            tx_drain();
            if (now_ms() - t0 > 100) return;   // ESP32 bloqueado: no colgar el USB
        }
        tx_ring[tx_head] = *data++;
        tx_head = (tx_head + 1) & (TX_RING_SIZE - 1);
    }
}

static inline void tx_push_byte(uint8_t b) { tx_push(&b, 1); }

static inline bool uart_tx_fifo_empty(void) {
    return (uart_get_hw(HCI_UART)->fr & UART_UARTFR_TXFE_BITS) != 0;
}

static inline bool uart_cts_asserted(void) {
    return (uart_get_hw(HCI_UART)->fr & UART_UARTFR_CTS_BITS) != 0;
}

static void set_cts_fallback(bool on, const char *why) {
    if (on == cts_fallback) return;
    cts_fallback = on;
    uart_set_hw_flow(HCI_UART, !on, true);   // RTS siempre activo
    if (on) {
        st_cts_events++;
        dlog("CTS DESACTIVADO (%s). D19 -> GP2 en alto: ESP32 reiniciando o cable flojo.", why);
    } else {
        dlog("CTS reactivado: D19 -> GP2 estable otra vez.");
    }
}

//--------------------------------------------------------------------+
// Colas de paquetes ESP32 -> USB
//--------------------------------------------------------------------+
typedef struct { uint16_t len; uint8_t data[EVT_MAX]; } evt_slot_t;
typedef struct { uint16_t len; uint8_t data[ACL_MAX]; } acl_slot_t;

static evt_slot_t evt_q[EVT_SLOTS];
static uint8_t    evt_head, evt_tail, evt_count;  // head = slot que se esta llenando
static bool       evt_busy;

static acl_slot_t acl_q[ACL_SLOTS];
static uint8_t    acl_head, acl_tail, acl_count;
static bool       acl_busy;

static void queues_flush(void) {
    evt_tail = evt_head; evt_count = 0; evt_busy = false;
    acl_tail = acl_head; acl_count = 0; acl_busy = false;
}

//--------------------------------------------------------------------+
// Parser H4 (UART del ESP32)
//--------------------------------------------------------------------+
typedef enum { P_TYPE, P_HDR, P_PAYLOAD } pstate_t;

static struct {
    pstate_t state;
    uint8_t  type;
    uint8_t  hdr_len;
    uint16_t pos;
    uint16_t remaining;
    bool     discard;
    uint8_t  hdr[4];
    uint8_t *dst;
    uint16_t dst_max;
} p;

static void parser_reset(void) { p.state = P_TYPE; }

static bool slot_available(uint8_t type) {
    if (type == H4_EVT) return evt_count < EVT_SLOTS;
    if (type == H4_ACL) return acl_count < ACL_SLOTS;
    return true;
}

static void packet_commit(void) {
    if (p.discard) return;

    if (p.type == H4_EVT) {
        uint8_t *e = evt_q[evt_head].data;
        // Diagnostico del ESP32: al serial, no a Linux (no cuenta como respuesta del controller)
        if (e[0] == EVT_VENDOR && p.pos >= 4 && e[2] == DIAG_MAGIC0 && e[3] == DIAG_MAGIC1) {
            st_diag_msgs++;
            log_line("[ESP32] ", (const char *)&e[4], p.pos - 4);
            return;
        }
    }

    // Respuesta real del controller = el cable de vuelta (D5 -> GP1) funciona
    link_ok = true;
    cmd_pending_since = 0;

    if (p.type == H4_EVT) {
        evt_q[evt_head].len = p.pos;
        evt_head = (evt_head + 1) % EVT_SLOTS;
        evt_count++;
        st_evts_in++;
    } else if (p.type == H4_ACL) {
        acl_q[acl_head].len = p.pos;
        acl_head = (acl_head + 1) % ACL_SLOTS;
        acl_count++;
        st_acl_in++;
    }
}

static void h4_parse(void) {
    while (rx_count()) {
        uint8_t b = rx_ring[rx_tail];

        if (p.state == P_TYPE) {
            if (b != H4_EVT && b != H4_ACL && b != H4_SCO) {
                rx_tail = (rx_tail + 1) & (RX_RING_SIZE - 1);  // basura: buscar inicio
                continue;
            }
            if (!slot_available(b)) return;  // USB atrasado: esperar (backpressure)

            rx_tail = (rx_tail + 1) & (RX_RING_SIZE - 1);
            p.type    = b;
            p.pos     = 0;
            p.discard = (b == H4_SCO);
            p.hdr_len = (b == H4_EVT) ? 2 : (b == H4_ACL) ? 4 : 3;
            if (b == H4_EVT)      { p.dst = evt_q[evt_head].data; p.dst_max = EVT_MAX; }
            else if (b == H4_ACL) { p.dst = acl_q[acl_head].data; p.dst_max = ACL_MAX; }
            else                  { p.dst = NULL; p.dst_max = 0; }
            p.state = P_HDR;
            continue;
        }

        rx_tail = (rx_tail + 1) & (RX_RING_SIZE - 1);

        if (p.state == P_HDR) {
            p.hdr[p.pos] = b;
            if (!p.discard) p.dst[p.pos] = b;
            p.pos++;
            if (p.pos == p.hdr_len) {
                if (p.type == H4_EVT)      p.remaining = p.hdr[1];
                else if (p.type == H4_ACL) p.remaining = (uint16_t)(p.hdr[2] | (p.hdr[3] << 8));
                else                       p.remaining = p.hdr[2];

                if (!p.discard && (uint32_t)p.hdr_len + p.remaining > p.dst_max) {
                    p.discard = true;  // demasiado grande: consumir sin perder el sync
                }
                if (p.remaining == 0) { packet_commit(); p.state = P_TYPE; }
                else                  { p.state = P_PAYLOAD; }
            }
            continue;
        }

        // P_PAYLOAD
        if (!p.discard) p.dst[p.pos] = b;
        p.pos++;
        if (--p.remaining == 0) {
            packet_commit();
            p.state = P_TYPE;
        }
    }
}

//--------------------------------------------------------------------+
// Autotest: HCI_Reset directo al ESP32 (sin Linux)
//--------------------------------------------------------------------+
typedef enum { ST_OK, ST_NO_REPLY, ST_CTS_BLOCKED } st_result_t;

static bool is_reset_reply(const evt_slot_t *e) {
    // Command Complete: 0E len num op_lo op_hi status
    if (e->len >= 5 && e->data[0] == 0x0E && e->data[3] == 0x03 && e->data[4] == 0x0C) return true;
    // Command Status:   0F len status num op_lo op_hi
    if (e->len >= 6 && e->data[0] == 0x0F && e->data[4] == 0x03 && e->data[5] == 0x0C) return true;
    return false;
}

static st_result_t esp32_selftest(void) {
    static const uint8_t hci_reset[] = { H4_CMD, 0x03, 0x0C, 0x00 };

    parser_reset();
    queues_flush();
    link_ok = false;

    tx_push(hci_reset, sizeof(hci_reset));

    uint32_t t0 = now_ms();
    while (now_ms() - t0 < 500) {
        tx_drain();
        h4_parse();
        led_update();

        // El comando no sale de la FIFO: el ESP32 no nos da CTS
        if (!cts_fallback && now_ms() - t0 > 150 &&
            (tx_count() || !uart_tx_fifo_empty()) && !uart_cts_asserted()) {
            return ST_CTS_BLOCKED;
        }

        while (evt_count) {
            bool ok = is_reset_reply(&evt_q[evt_tail]);
            evt_tail = (evt_tail + 1) % EVT_SLOTS;
            evt_count--;
            if (ok) {
                queues_flush();
                return ST_OK;
            }
        }
    }

    queues_flush();
    return ST_NO_REPLY;
}

//--------------------------------------------------------------------+
// Envio USB (ESP32 -> Linux)
//--------------------------------------------------------------------+
static void usb_pump(void) {
    if (!tud_mounted()) return;

    if (!evt_busy && evt_count) {
        if (tud_bt_event_send(evt_q[evt_tail].data, evt_q[evt_tail].len)) evt_busy = true;
    }
    if (!acl_busy && acl_count) {
        if (tud_bt_acl_data_send(acl_q[acl_tail].data, acl_q[acl_tail].len)) acl_busy = true;
    }
}

void tud_bt_event_sent_cb(uint16_t sent_bytes) {
    (void)sent_bytes;
    if (evt_count) {
        evt_tail = (evt_tail + 1) % EVT_SLOTS;
        evt_count--;
    }
    evt_busy = false;
}

void tud_bt_acl_data_sent_cb(uint16_t sent_bytes) {
    (void)sent_bytes;
    if (acl_count) {
        acl_tail = (acl_tail + 1) % ACL_SLOTS;
        acl_count--;
    }
    acl_busy = false;
}

//--------------------------------------------------------------------+
// Recepcion USB (Linux -> ESP32)
//--------------------------------------------------------------------+
void tud_bt_hci_cmd_cb(void *hci_cmd, size_t cmd_len) {
    const uint8_t *c = (const uint8_t *)hci_cmd;
    st_cmds++;
    if (!cmd_pending_since) {
        cmd_pending_since  = now_ms() | 1;
        cmd_pending_opcode = (cmd_len >= 2) ? (uint16_t)(c[0] | (c[1] << 8)) : 0;
    }
    tx_push_byte(H4_CMD);
    tx_push(c, (uint32_t)cmd_len);
    tx_drain();
}

// El ACL llega en trozos de 64 bytes (tamano del endpoint): se reconstruye
// el limite de cada paquete con su cabecera para meter el 0x02 donde toca.
static struct {
    uint8_t  hdr[4];
    uint8_t  hdr_pos;
    uint16_t remaining;
} acl_out;

void tud_bt_acl_data_received_cb(void *acl_data, uint16_t data_len) {
    const uint8_t *d = (const uint8_t *)acl_data;

    for (uint16_t i = 0; i < data_len; i++) {
        uint8_t b = d[i];
        if (acl_out.hdr_pos < 4) {
            if (acl_out.hdr_pos == 0) { tx_push_byte(H4_ACL); st_acl_out++; }
            tx_push_byte(b);
            acl_out.hdr[acl_out.hdr_pos++] = b;
            if (acl_out.hdr_pos == 4) {
                acl_out.remaining = (uint16_t)(acl_out.hdr[2] | (acl_out.hdr[3] << 8));
                if (acl_out.remaining == 0) acl_out.hdr_pos = 0;
            }
        } else {
            tx_push_byte(b);
            if (--acl_out.remaining == 0) acl_out.hdr_pos = 0;
        }
    }
    tx_drain();
}

//--------------------------------------------------------------------+
// Estado del USB
//--------------------------------------------------------------------+
static void usb_state_reset(void) {
    queues_flush();
    acl_out.hdr_pos = 0;
    acl_out.remaining = 0;
    cmd_pending_since = 0;
}

void tud_mount_cb(void) {
    usb_state_reset();
    dlog("USB conectado: Linux ya ve el dongle (Bluetooth + este serial).");
}

void tud_umount_cb(void) { usb_state_reset(); }

//--------------------------------------------------------------------+
// Vigilancia en tiempo real
//--------------------------------------------------------------------+
static void watchdogs(void) {
    uint32_t now = now_ms();
    bool cts = uart_cts_asserted();

    if (!cts_fallback) {
        // CTS: hay datos esperando y el ESP32 no nos deja mandar
        bool pending = tx_count() || !uart_tx_fifo_empty();
        if (pending && !cts) {
            if (!cts_blocked_since) cts_blocked_since = now | 1;
            else if (now - cts_blocked_since > CTS_STALL_MS) set_cts_fallback(true, "bloqueado en uso");
        } else {
            cts_blocked_since = 0;
        }
        cts_good_since = 0;
    } else {
        // Si D19 vuelve a estar estable, reactivar el flow control
        if (cts) {
            if (!cts_good_since) cts_good_since = now | 1;
            else if (now - cts_good_since > CTS_RECOVER_MS) set_cts_fallback(false, "");
        } else {
            cts_good_since = 0;
        }
    }

    // Link: Linux mando un comando y el ESP32 no contesta
    if (cmd_pending_since && now - cmd_pending_since > LINK_TIMEOUT_MS) {
        st_link_lost++;
        dlog("El ESP32 NO contesto el comando 0x%04X en %d ms (ESP32 reiniciado o cable D5 -> GP1).",
             cmd_pending_opcode, LINK_TIMEOUT_MS);
        link_ok = false;
        cmd_pending_since = 0;
    }
}

static void stats_report(void) {
    static uint32_t last;
    uint32_t now = now_ms();
    if (now - last < STATS_EVERY_MS) return;
    last = now;
    dlog("Linux->BT: %lu cmd, %lu ACL | BT->Linux: %lu evt, %lu ACL | ESP32 msgs: %lu | link %s | CTS %s%s",
         (unsigned long)st_cmds, (unsigned long)st_acl_out,
         (unsigned long)st_evts_in, (unsigned long)st_acl_in, (unsigned long)st_diag_msgs,
         link_ok ? "OK" : "CAIDO",
         cts_fallback ? "DESACTIVADO" : "OK",
         uart_cts_asserted() ? "" : " (D19 en alto ahora)");
}

//--------------------------------------------------------------------+
// Init
//--------------------------------------------------------------------+
static void esp32_reset(void) {
#if USE_ESP_EN_RESET
    // EN como open-drain: bajarlo un rato y soltarlo (el ESP32 tiene pull-up)
    gpio_init(PIN_ESP_EN);
    gpio_put(PIN_ESP_EN, 0);
    gpio_set_dir(PIN_ESP_EN, GPIO_OUT);
    sleep_ms(50);
    gpio_set_dir(PIN_ESP_EN, GPIO_IN);
    gpio_disable_pulls(PIN_ESP_EN);
    dlog("ESP32 reseteado por GP4 -> EN, esperando %d ms a que arranque...", ESP_BOOT_WAIT_MS);
#endif
    // Mientras arranca, ir leyendo (el ESP32 manda su motivo de reinicio por aqui)
    uint32_t t0 = now_ms();
    while (now_ms() - t0 < ESP_BOOT_WAIT_MS) {
        h4_parse();
        queues_flush();   // nada de eventos viejos para Linux
        led_update();
        sleep_ms(5);
    }
}

static void hci_uart_init(void) {
    uart_init(HCI_UART, HCI_BAUD);
    gpio_set_function(PIN_HCI_TX,  GPIO_FUNC_UART);
    gpio_set_function(PIN_HCI_RX,  GPIO_FUNC_UART);
    gpio_set_function(PIN_HCI_CTS, GPIO_FUNC_UART);
    gpio_set_function(PIN_HCI_RTS, GPIO_FUNC_UART);
    gpio_pull_up(PIN_HCI_RX);
    gpio_pull_up(PIN_HCI_CTS);   // cable suelto = CTS bloqueado (deteccion fiable)

    uart_set_format(HCI_UART, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(HCI_UART, true, true);
    uart_set_fifo_enabled(HCI_UART, true);

    irq_set_exclusive_handler(HCI_UART_IRQ, on_uart_irq);
    irq_set_enabled(HCI_UART_IRQ, true);
    uart_set_irq_enables(HCI_UART, true, false);
}

int main(void) {
    led_init();
    led_update();
    dlog("===== Sugar BT Dongle v3 (RP2040) arrancando =====");

    hci_uart_init();
    esp32_reset();

    // Buscar al ESP32 antes de presentarnos a Linux
    bool found = false;
    for (int i = 0; i < SELFTEST_TRIES; i++) {
        st_result_t r = esp32_selftest();
        if (r == ST_OK) {
            dlog("Autotest OK: el ESP32 contesto HCI_Reset (intento %d). Cables de datos bien.", i + 1);
            link_ok = true;
            found = true;
            break;
        }
        if (r == ST_CTS_BLOCKED) {
            set_cts_fallback(true, "autotest");
            continue;
        }
        dlog("Autotest intento %d: el ESP32 no contesta todavia...", i + 1);
        sleep_with_led(250);
    }
    if (!found) {
        dlog("Autotest FALLO: el ESP32 nunca contesto. Revisa D5 -> GP1, GP0 -> D18, GND y 5V -> VIN.");
    }

    parser_reset();
    queues_flush();
    boot_done = true;

    tusb_init();

    while (true) {
        tud_task();
        h4_parse();
        rx_resume_if_needed();
        usb_pump();
        tx_drain();
        watchdogs();
        stats_report();
        led_update();
        log_flush_cdc();
    }
}
