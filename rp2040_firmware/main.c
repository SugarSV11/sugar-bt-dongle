/*
 * Sugar BT Dongle v4 - RP2040-Zero (la parte USB del adaptador)
 * Copyright (C) 2026 SugarSV11 - GPL-3.0-or-later
 *
 *   Linux (BlueZ) --USB--> RP2040 --UART H4 921600--> ESP32 (radio Bluetooth)
 *
 * Para Linux esto es un adaptador Bluetooth USB normal (driver btusb):
 * audifonos (musica Y microfono), parlantes, controles, teclados, mouse,
 * celulares... todo lo maneja BlueZ. El ESP32 es solo la antena.
 *
 * Autorrecuperacion: si el ESP32 se cuelga o se reinicia solo, el RP2040 lo
 * reinicia por GP4 -> EN, comprueba que contesta y "desenchufa y enchufa"
 * el USB para que Linux reconfigure el adaptador. Los dispositivos
 * emparejados vuelven a conectarse solos.
 *
 * Ademas: puerto serie de diagnostico (/dev/ttyACM*) y LED de estado.
 *
 * Pines (UART0 @ 921600, RTS/CTS):
 *   GP0 TX  -> ESP32 GPIO18 (RX)
 *   GP1 RX  <- ESP32 GPIO5  (TX)
 *   GP2 CTS <- ESP32 GPIO19 (RTS)
 *   GP3 RTS -> ESP32 GPIO23 (CTS)
 *   GP4     -> ESP32 EN     (reset)
 *   5V      -> ESP32 VIN,  GND -> GND
 *
 * LED (WS2812 en GP16):
 *   azul parpadeando    -> arrancando / buscando al ESP32
 *   verde               -> todo bien
 *   amarillo            -> funciona, pero sin CTS (revisa GP2 <- GPIO19)
 *   morado parpadeando  -> recuperando al ESP32
 *   rojo parpadeando    -> el ESP32 no responde (reintenta solo)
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
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "tusb.h"
#include "sugar_bth.h"
#include "ws2812.pio.h"

//--------------------------------------------------------------------+
// Configuracion
//--------------------------------------------------------------------+
#define FW_VERSION         "4.0.2"

#define HCI_UART           uart0
#define HCI_UART_IRQ       UART0_IRQ
#define HCI_BAUD           921600

#define PIN_HCI_TX         0
#define PIN_HCI_RX         1
#define PIN_HCI_CTS        2
#define PIN_HCI_RTS        3
#define PIN_ESP_EN         4
#define PIN_LED            16

#define ESP_RESET_LOW_MS   60
#define ESP_FIND_MS        6000   // tiempo maximo para que el ESP32 conteste tras reset
#define CMD_TIMEOUT_MS     1500   // Linux mando un comando y no hay respuesta
#define PROBE_EVERY_MS     2000   // latido cuando no hay comandos
#define PROBE_TIMEOUT_MS   1000
#define CTS_REBOOT_MS      300    // CTS en alto tanto tiempo = ESP32 reiniciandose
#define RETRY_MIN_MS       3000   // reintentos si el ESP32 no aparece
#define RETRY_MAX_MS       30000
#define STATS_EVERY_MS     10000
#define WATCHDOG_MS        4000

#define LED_BRIGHT         24
#define LED_ORDER_RGB      0      // 1 si los colores salen cambiados

// H4
#define H4_CMD             0x01
#define H4_ACL             0x02
#define H4_SCO             0x03
#define H4_EVT             0x04

// HCI
#define EVT_CONN_COMPLETE      0x03
#define EVT_DISCONN_COMPLETE   0x05
#define EVT_CMD_COMPLETE       0x0E
#define EVT_CMD_STATUS         0x0F
#define EVT_HW_ERROR           0x10
#define EVT_SYNC_CONN_COMPLETE 0x2C

#define OP_RESET               0x0C03
#define OP_READ_CLASS          0x0C23
#define OP_WRITE_CLASS         0x0C24
#define OP_READ_LOCAL_VERSION  0x1001
#define OP_READ_VOICE_SETTING  0x0C25
#define VOICE_16BIT            0x0060   // CVSD, PCM lineal 16 bits (lo normal)

// Tamanos
#define EVT_MAX            (2 + 255)
#define ACL_MAX            (4 + 1024)
#define SCO_MAX            (3 + 255)
#define CMD_MAX            (3 + 255)
#define EVT_SLOTS          16
#define ACL_SLOTS          10
#define HELD_CMD_SLOTS     4
#define MAX_SCO_LINKS      3

#define RX_RING_SIZE       8192    // potencias de 2
#define TX_RING_SIZE       16384
#define SCO_IN_SIZE        4096
#define LOG_RING_SIZE      8192

static inline uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

//--------------------------------------------------------------------+
// Estado
//--------------------------------------------------------------------+
typedef enum { ST_BOOT, ST_RUN, ST_RECOVER, ST_DEAD } run_state_t;

static run_state_t state = ST_BOOT;
static bool        usb_started;
static bool        cts_fallback;

static volatile bool recover_requested;
static const char   *recover_reason;
static uint32_t      dead_retry_at, dead_retry_ms = RETRY_MIN_MS;

// Comandos de Linux pendientes de respuesta
static uint8_t  cmd_outstanding;
static uint32_t cmd_last_progress;
static uint16_t cmd_last_opcode;
static uint32_t last_cmd_activity;

// Latido propio (comando que Linux no ve)
static bool     probe_pending;
static uint16_t probe_opcode;
static uint32_t probe_sent_at;
static bool     class_known;
static uint8_t  class_value[3];
static uint8_t  class_mismatch;

// Comandos de Linux retenidos mientras hay un latido en curso
static uint8_t  held_cmd[HELD_CMD_SLOTS][CMD_MAX];
static uint16_t held_len[HELD_CMD_SLOTS];
static uint8_t  held_count;

// CTS
static uint32_t cts_high_since;

// Conexiones de audio activas (handles SCO/eSCO)
static uint16_t sco_handles[MAX_SCO_LINKS];
static uint8_t  sco_handle_count;

// Estadisticas
static uint32_t st_cmds, st_evts, st_acl_out, st_acl_in, st_sco_out, st_sco_in;
static uint32_t st_sco_drop, st_garbage, st_recoveries, st_probes;

//--------------------------------------------------------------------+
// Log de diagnostico -> serial USB
//--------------------------------------------------------------------+
static char     log_ring[LOG_RING_SIZE];
static uint32_t log_head, log_tail;

static void log_put(const char *s, size_t n) {
    for (size_t i = 0; i < n; i++) {
        uint32_t next = (log_head + 1) & (LOG_RING_SIZE - 1);
        if (next == log_tail) log_tail = (log_tail + 1) & (LOG_RING_SIZE - 1);
        log_ring[log_head] = s[i];
        log_head = next;
    }
}

static void dlog(const char *fmt, ...) {
    char buf[220];
    uint32_t t = now_ms();
    int p = snprintf(buf, sizeof(buf), "[%5lu.%03lu] ", (unsigned long)(t / 1000), (unsigned long)(t % 1000));
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + p, sizeof(buf) - (size_t)p - 2, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    size_t len = (size_t)p + (size_t)n;
    if (len > sizeof(buf) - 2) len = sizeof(buf) - 2;
    buf[len++] = '\r';
    buf[len++] = '\n';
    log_put(buf, len);
}

static void log_flush_cdc(void) {
    if (!usb_started || !tud_cdc_connected()) return;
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

// Escribir "bootsel" en el puerto de diagnostico (o abrirlo a 1200 baudios)
// reinicia el RP2040 en modo grabacion, sin apretar BOOT.
static void enter_bootsel(void) {
    dlog("Entrando en modo grabacion (BOOTSEL)...");
    log_flush_cdc();
    tud_task();
    sleep_ms(100);
    reset_usb_boot(0, 0);
}

void tud_cdc_rx_cb(uint8_t itf) {
    (void)itf;
    static const char magic[] = "bootsel";
    static uint8_t matched;
    uint8_t buf[64];
    while (tud_cdc_available()) {
        uint32_t n = tud_cdc_read(buf, sizeof(buf));
        for (uint32_t i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
            if (c == magic[matched]) {
                if (++matched == sizeof(magic) - 1) enter_bootsel();
            } else {
                matched = (c == magic[0]) ? 1 : 0;
            }
        }
    }
}

void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *coding) {
    (void)itf;
    if (coding->bit_rate == 1200) enter_bootsel();
}

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts) {
    (void)itf; (void)rts;
    if (dtr) dlog("Diagnostico abierto. Sugar BT Dongle v" FW_VERSION);
}

//--------------------------------------------------------------------+
// LED
//--------------------------------------------------------------------+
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

static void led_update(void) {
    static uint32_t last_toggle;
    static int      last_key = -1;
    static bool     on;

    uint8_t r = 0, g = 0, b = 0;
    uint32_t period = 0;
    int key;

    switch (state) {
    case ST_BOOT:    b = LED_BRIGHT;                   period = 400; key = 0; break;
    case ST_RECOVER: r = LED_BRIGHT; b = LED_BRIGHT;   period = 120; key = 1; break;
    case ST_DEAD:    r = LED_BRIGHT;                   period = 150; key = 2; break;
    default:
        if (cts_fallback) { r = LED_BRIGHT; g = LED_BRIGHT; key = 3; }
        else              { g = LED_BRIGHT;                 key = 4; }
        break;
    }

    uint32_t now = now_ms();
    if (period == 0) {
        if (key != last_key) { last_key = key; led_put(r, g, b); }
        return;
    }
    if (key != last_key || now - last_toggle >= period) {
        last_key = key;
        last_toggle = now;
        on = !on;
        if (on) led_put(r, g, b);
        else    led_put(0, 0, 0);
    }
}

//--------------------------------------------------------------------+
// UART: anillos de recepcion (IRQ) y envio
//--------------------------------------------------------------------+
static uint8_t           rx_ring[RX_RING_SIZE];
static volatile uint32_t rx_head, rx_tail;
static volatile bool     rx_irq_paused;

static uint8_t  tx_ring[TX_RING_SIZE];
static uint32_t tx_head, tx_tail;

static inline uint32_t rx_count(void) { return (rx_head - rx_tail) & (RX_RING_SIZE - 1); }
static inline uint32_t tx_count(void) { return (tx_head - tx_tail) & (TX_RING_SIZE - 1); }
static inline uint32_t tx_free(void)  { return (TX_RING_SIZE - 1) - tx_count(); }

// Si el anillo se llena se pausa la IRQ: la FIFO se llena, RTS sube y el
// ESP32 espera (control de flujo por hardware, nada se pierde).
static void on_uart_irq(void) {
    while (uart_is_readable(HCI_UART)) {
        uint32_t next = (rx_head + 1) & (RX_RING_SIZE - 1);
        if (next == rx_tail) {
            uart_set_irqs_enabled(HCI_UART, false, false);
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
        uart_set_irqs_enabled(HCI_UART, true, false);
    }
}

static void tx_drain(void) {
    while (tx_count() && uart_is_writable(HCI_UART)) {
        uart_get_hw(HCI_UART)->dr = tx_ring[tx_tail];
        tx_tail = (tx_tail + 1) & (TX_RING_SIZE - 1);
    }
}

// Mete un paquete H4 entero (tipo + datos) o nada: los paquetes de
// distintas fuentes nunca se mezclan a medias.
static bool tx_packet(uint8_t type, const uint8_t *d1, uint32_t n1, const uint8_t *d2, uint32_t n2) {
    if (tx_free() < 1 + n1 + n2) return false;
    tx_ring[tx_head] = type;
    tx_head = (tx_head + 1) & (TX_RING_SIZE - 1);
    for (uint32_t i = 0; i < n1; i++) { tx_ring[tx_head] = d1[i]; tx_head = (tx_head + 1) & (TX_RING_SIZE - 1); }
    for (uint32_t i = 0; i < n2; i++) { tx_ring[tx_head] = d2[i]; tx_head = (tx_head + 1) & (TX_RING_SIZE - 1); }
    tx_drain();
    return true;
}

static inline bool uart_tx_idle(void) {
    return (uart_get_hw(HCI_UART)->fr & UART_UARTFR_TXFE_BITS) && !(uart_get_hw(HCI_UART)->fr & UART_UARTFR_BUSY_BITS);
}

static inline bool cts_asserted(void) {
    return (uart_get_hw(HCI_UART)->fr & UART_UARTFR_CTS_BITS) != 0;
}

static void hci_uart_init(void) {
    static bool irq_installed;

    uart_deinit(HCI_UART);
    uart_init(HCI_UART, HCI_BAUD);
    gpio_set_function(PIN_HCI_TX,  GPIO_FUNC_UART);
    gpio_set_function(PIN_HCI_RX,  GPIO_FUNC_UART);
    gpio_set_function(PIN_HCI_CTS, GPIO_FUNC_UART);
    gpio_set_function(PIN_HCI_RTS, GPIO_FUNC_UART);
    gpio_pull_up(PIN_HCI_RX);
    gpio_pull_up(PIN_HCI_CTS);   // ESP32 apagado/reiniciando = CTS en alto

    uart_set_format(HCI_UART, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(HCI_UART, !cts_fallback, true);
    uart_set_fifo_enabled(HCI_UART, true);

    uint32_t irq = save_and_disable_interrupts();
    rx_head = rx_tail = 0;
    rx_irq_paused = false;
    restore_interrupts(irq);
    tx_head = tx_tail = 0;

    if (!irq_installed) {
        irq_set_exclusive_handler(HCI_UART_IRQ, on_uart_irq);
        irq_installed = true;
    }
    irq_set_enabled(HCI_UART_IRQ, true);
    uart_set_irqs_enabled(HCI_UART, true, false);
}

//--------------------------------------------------------------------+
// Colas ESP32 -> USB
//--------------------------------------------------------------------+
typedef struct { uint16_t len; uint8_t data[EVT_MAX]; } evt_slot_t;
typedef struct { uint16_t len; uint8_t data[ACL_MAX]; } acl_slot_t;

static evt_slot_t evt_q[EVT_SLOTS];
static uint8_t    evt_head, evt_tail, evt_count;
static bool       evt_busy;

static acl_slot_t acl_q[ACL_SLOTS];
static uint8_t    acl_head, acl_tail, acl_count;
static bool       acl_busy;

// Audio ESP32 -> Linux (flujo de paquetes SCO completos)
static uint8_t  sco_in[SCO_IN_SIZE];
static uint32_t sco_in_head, sco_in_tail;
static inline uint32_t sco_in_count(void) { return (sco_in_head - sco_in_tail) & (SCO_IN_SIZE - 1); }

// Audio Linux -> ESP32 (paquete SCO que se esta armando)
static struct {
    uint8_t  buf[SCO_MAX];
    uint16_t pos, need;
} scoo;

static void queues_flush(void) {
    evt_tail = evt_head; evt_count = 0; evt_busy = false;
    acl_tail = acl_head; acl_count = 0; acl_busy = false;
    sco_in_tail = sco_in_head;
}

//--------------------------------------------------------------------+
// Conexiones de audio
//--------------------------------------------------------------------+
static void sco_link_add(uint16_t h) {
    for (int i = 0; i < sco_handle_count; i++) if (sco_handles[i] == h) return;
    if (sco_handle_count < MAX_SCO_LINKS) sco_handles[sco_handle_count++] = h;
    dlog("Audio de llamada conectado (handle 0x%03X)", h);
}

static void sco_link_remove(uint16_t h) {
    for (int i = 0; i < sco_handle_count; i++) {
        if (sco_handles[i] == h) {
            sco_handles[i] = sco_handles[--sco_handle_count];
            dlog("Audio de llamada cerrado (handle 0x%03X)", h);
            return;
        }
    }
}

static bool sco_link_known(uint16_t h) {
    for (int i = 0; i < sco_handle_count; i++) if (sco_handles[i] == h) return true;
    return false;
}

//--------------------------------------------------------------------+
// Recuperacion
//--------------------------------------------------------------------+
static void request_recovery(const char *why) {
    if (state != ST_RUN || recover_requested) return;
    recover_requested = true;
    recover_reason = why;
}

//--------------------------------------------------------------------+
// Eventos del ESP32: espiar lo necesario antes de pasarlos a Linux.
// Devuelve false si el evento es nuestro (latido) y no va a Linux.
//--------------------------------------------------------------------+
static bool event_inspect(uint8_t *e, uint16_t len) {
    uint8_t code = e[0];

    if (code == EVT_CMD_COMPLETE && len >= 5) {
        uint16_t op = (uint16_t)(e[3] | (e[4] << 8));
        if (probe_pending && op == probe_opcode) {
            probe_pending = false;
            if (op == OP_READ_CLASS && class_known && len >= 9 && e[5] == 0) {
                if (memcmp(&e[6], class_value, 3) == 0) class_mismatch = 0;
                else if (++class_mismatch >= 2)
                    request_recovery("el ESP32 se reinicio solo (perdio la configuracion)");
            }
            return false;
        }
        if (op == OP_READ_VOICE_SETTING && len >= 8 && e[5] == 0) {
            // btusb elige el ancho del canal de audio segun este valor. El ESP32
            // reporta 8 bits por defecto, pero las llamadas se arman en 16 bits
            // (lo pide PipeWire): sin esto Linux abre un canal demasiado angosto
            // y se pierde la mayor parte del audio del microfono.
            uint16_t vs = (uint16_t)(e[6] | (e[7] << 8));
            if (!(vs & 0x0020)) {
                dlog("Voice setting del ESP32 0x%04X -> se informa 0x%04X a Linux", vs, VOICE_16BIT);
                e[6] = (uint8_t)(VOICE_16BIT & 0xFF);
                e[7] = (uint8_t)(VOICE_16BIT >> 8);
            }
        }
        if (op != 0 && cmd_outstanding) { cmd_outstanding--; cmd_last_progress = now_ms(); }
        return true;
    }
    if (code == EVT_CMD_STATUS && len >= 6) {
        uint16_t op = (uint16_t)(e[4] | (e[5] << 8));
        if (probe_pending && op == probe_opcode) { probe_pending = false; return false; }
        if (op != 0 && cmd_outstanding) { cmd_outstanding--; cmd_last_progress = now_ms(); }
        return true;
    }
    if (code == EVT_SYNC_CONN_COMPLETE && len >= 5 && e[2] == 0) {
        sco_link_add((uint16_t)((e[3] | (e[4] << 8)) & 0x0FFF));
    } else if (code == EVT_CONN_COMPLETE && len >= 12 && e[2] == 0 && e[11] == 0x00) {
        sco_link_add((uint16_t)((e[3] | (e[4] << 8)) & 0x0FFF));
    } else if (code == EVT_DISCONN_COMPLETE && len >= 5 && e[2] == 0) {
        sco_link_remove((uint16_t)((e[3] | (e[4] << 8)) & 0x0FFF));
    } else if (code == EVT_HW_ERROR) {
        dlog("El ESP32 reporto error de hardware 0x%02X", len >= 3 ? e[2] : 0);
        request_recovery("error de hardware del ESP32");
    }
    return true;
}

//--------------------------------------------------------------------+
// Parser H4 (lo que llega del ESP32)
//--------------------------------------------------------------------+
typedef enum { P_TYPE, P_HDR, P_PAYLOAD } pstate_t;

static struct {
    pstate_t state;
    uint8_t  type, hdr_len;
    uint16_t pos, remaining;
    bool     discard;
    uint8_t *dst;
    uint16_t dst_max;
} p;

static uint8_t sco_rx_buf[SCO_MAX];

static void parser_reset(void) { p.state = P_TYPE; }

static void packet_commit(void) {
    if (p.discard) return;

    if (p.type == H4_EVT) {
        if (!event_inspect(evt_q[evt_head].data, p.pos)) return;
        evt_q[evt_head].len = p.pos;
        evt_head = (evt_head + 1) % EVT_SLOTS;
        evt_count++;
        st_evts++;
    } else if (p.type == H4_ACL) {
        acl_q[acl_head].len = p.pos;
        acl_head = (acl_head + 1) % ACL_SLOTS;
        acl_count++;
        st_acl_in++;
    } else if (p.type == H4_SCO) {
        // Solo si Linux tiene abierto el audio y hay lugar; si no, se descarta
        if (sbth_sco_alt() && (SCO_IN_SIZE - 1 - sco_in_count()) >= p.pos) {
            for (uint16_t i = 0; i < p.pos; i++) {
                sco_in[sco_in_head] = sco_rx_buf[i];
                sco_in_head = (sco_in_head + 1) & (SCO_IN_SIZE - 1);
            }
            st_sco_in++;
        } else {
            st_sco_drop++;
        }
    }
}

static void h4_parse(void) {
    while (rx_count()) {
        uint8_t b = rx_ring[rx_tail];

        if (p.state == P_TYPE) {
            if (b != H4_EVT && b != H4_ACL && b != H4_SCO) {
                rx_tail = (rx_tail + 1) & (RX_RING_SIZE - 1);
                st_garbage++;
                continue;
            }
            if (b == H4_EVT && evt_count >= EVT_SLOTS) return;   // USB atrasado: esperar
            if (b == H4_ACL && acl_count >= ACL_SLOTS) return;

            rx_tail = (rx_tail + 1) & (RX_RING_SIZE - 1);
            p.type = b;
            p.pos = 0;
            p.discard = false;
            if (b == H4_EVT)      { p.hdr_len = 2; p.dst = evt_q[evt_head].data; p.dst_max = EVT_MAX; }
            else if (b == H4_ACL) { p.hdr_len = 4; p.dst = acl_q[acl_head].data; p.dst_max = ACL_MAX; }
            else                  { p.hdr_len = 3; p.dst = sco_rx_buf;           p.dst_max = SCO_MAX; }
            p.state = P_HDR;
            continue;
        }

        rx_tail = (rx_tail + 1) & (RX_RING_SIZE - 1);

        if (p.state == P_HDR) {
            p.dst[p.pos++] = b;
            if (p.pos == p.hdr_len) {
                if (p.type == H4_EVT)      p.remaining = p.dst[1];
                else if (p.type == H4_ACL) p.remaining = (uint16_t)(p.dst[2] | (p.dst[3] << 8));
                else                       p.remaining = p.dst[2];
                if ((uint32_t)p.hdr_len + p.remaining > p.dst_max) p.discard = true;
                if (p.remaining == 0) { packet_commit(); p.state = P_TYPE; }
                else                  p.state = P_PAYLOAD;
            }
            continue;
        }

        if (!p.discard) p.dst[p.pos] = b;
        p.pos++;
        if (--p.remaining == 0) {
            packet_commit();
            p.state = P_TYPE;
        }
    }
}

//--------------------------------------------------------------------+
// USB -> Linux
//--------------------------------------------------------------------+
static void usb_pump(void) {
    if (!sbth_ready()) return;
    if (!evt_busy && evt_count && sbth_evt_send(evt_q[evt_tail].data, evt_q[evt_tail].len)) evt_busy = true;
    if (!acl_busy && acl_count && sbth_acl_send(acl_q[acl_tail].data, acl_q[acl_tail].len)) acl_busy = true;
}

void sbth_evt_sent_cb(void) {
    if (evt_count) { evt_tail = (evt_tail + 1) % EVT_SLOTS; evt_count--; }
    evt_busy = false;
    usb_pump();
}

void sbth_acl_sent_cb(void) {
    if (acl_count) { acl_tail = (acl_tail + 1) % ACL_SLOTS; acl_count--; }
    acl_busy = false;
    usb_pump();
}

uint16_t sbth_sco_in_fill_cb(uint8_t *buf, uint16_t max) {
    uint16_t n = 0;
    while (n < max && sco_in_count()) {
        buf[n++] = sco_in[sco_in_tail];
        sco_in_tail = (sco_in_tail + 1) & (SCO_IN_SIZE - 1);
    }
    return n;
}

void sbth_sco_alt_cb(uint8_t alt) {
    sco_in_tail = sco_in_head;
    memset(&scoo, 0, sizeof(scoo));
    if (alt) dlog("Linux abrio el canal de audio de llamadas (alternativa %u)", alt);
}

//--------------------------------------------------------------------+
// Linux -> ESP32: comandos
//--------------------------------------------------------------------+
static void cmd_snoop(const uint8_t *c, uint16_t len) {
    uint16_t op = (uint16_t)(c[0] | (c[1] << 8));
    if (op == OP_RESET) {
        class_known = false;                       // vuelve al valor de fabrica
        sco_handle_count = 0;
    } else if (op == OP_WRITE_CLASS && len >= 6) {
        memcpy(class_value, &c[3], 3);             // para detectar reinicios del ESP32
        class_known = true;
        class_mismatch = 0;
    }
}

static void cmd_forward(const uint8_t *c, uint16_t len) {
    uint32_t t0 = now_ms();
    while (!tx_packet(H4_CMD, c, len, NULL, 0)) {   // casi nunca: anillo lleno
        tx_drain();
        if (now_ms() - t0 > 50) return;
    }
    cmd_snoop(c, len);
    if (cmd_outstanding == 0) cmd_last_progress = now_ms();
    cmd_outstanding++;
    cmd_last_opcode = (uint16_t)(c[0] | (c[1] << 8));
    last_cmd_activity = now_ms();
    st_cmds++;
}

void sbth_hci_cmd_cb(const uint8_t *cmd, uint16_t len) {
    if (state != ST_RUN) return;   // durante la recuperacion Linux se desconecta igual
    if (probe_pending) {
        if (held_count < HELD_CMD_SLOTS) {
            memcpy(held_cmd[held_count], cmd, len);
            held_len[held_count++] = len;
        }
        return;
    }
    cmd_forward(cmd, len);
}

static void held_flush(void) {
    for (uint8_t i = 0; i < held_count; i++) cmd_forward(held_cmd[i], held_len[i]);
    held_count = 0;
}

//--------------------------------------------------------------------+
// Linux -> ESP32: ACL (con control de flujo hacia el USB)
//--------------------------------------------------------------------+
static struct {
    uint8_t  buf[ACL_MAX];
    uint16_t pos, need;
    bool     ready, discard;
} aclo;

static bool acl_tx_flush(void) {
    if (!aclo.ready) return true;
    if (!aclo.discard && !tx_packet(H4_ACL, aclo.buf, aclo.pos, NULL, 0)) return false;
    if (!aclo.discard) st_acl_out++;
    aclo.ready = false;
    aclo.pos = 0;
    aclo.need = 0;
    aclo.discard = false;
    return true;
}

uint16_t sbth_acl_out_cb(const uint8_t *d, uint16_t len) {
    if (!acl_tx_flush()) return 0;
    uint16_t i = 0;
    while (i < len) {
        uint8_t b = d[i++];
        if (aclo.pos < ACL_MAX) aclo.buf[aclo.pos] = b;
        aclo.pos++;
        if (aclo.pos == 4) {
            aclo.need = (uint16_t)(4 + (aclo.buf[2] | (aclo.buf[3] << 8)));
            aclo.discard = aclo.need > ACL_MAX;
        }
        if (aclo.pos >= 4 && aclo.pos == aclo.need) {
            aclo.ready = true;
            if (!acl_tx_flush()) return i;
        }
    }
    return i;
}

//--------------------------------------------------------------------+
// Linux -> ESP32: audio SCO (llega en frames de 1 ms)
//--------------------------------------------------------------------+

void sbth_sco_out_cb(const uint8_t *d, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        uint8_t b = d[i];
        if (scoo.pos < 3) {
            scoo.buf[scoo.pos++] = b;
            if (scoo.pos == 3) {
                uint16_t h = (uint16_t)((scoo.buf[0] | (scoo.buf[1] << 8)) & 0x0FFF);
                if (!sco_link_known(h) || scoo.buf[2] == 0) {
                    // Cabecera invalida (frame perdido): correr un byte y resincronizar
                    scoo.buf[0] = scoo.buf[1];
                    scoo.buf[1] = scoo.buf[2];
                    scoo.pos = 2;
                    continue;
                }
                scoo.need = (uint16_t)(3 + scoo.buf[2]);
            }
            continue;
        }
        scoo.buf[scoo.pos++] = b;
        if (scoo.pos == scoo.need) {
            if (tx_packet(H4_SCO, scoo.buf, scoo.need, NULL, 0)) st_sco_out++;
            else                                                 st_sco_drop++;
            scoo.pos = 0;
        }
    }
}

//--------------------------------------------------------------------+
// Arranque / reinicio del ESP32
//--------------------------------------------------------------------+
static void all_state_reset(void) {
    parser_reset();
    queues_flush();
    cmd_outstanding = 0;
    probe_pending = false;
    held_count = 0;
    class_known = false;
    sco_handle_count = 0;
    cts_high_since = 0;
    memset(&aclo, 0, sizeof(aclo));
    memset(&scoo, 0, sizeof(scoo));
}

static void service_wait(uint32_t ms) {
    uint32_t t0 = now_ms();
    while (now_ms() - t0 < ms) {
        watchdog_update();
        if (usb_started) { tud_task(); log_flush_cdc(); }
        led_update();
        sleep_ms(2);
    }
}

static void esp32_reset_pulse(void) {
    gpio_init(PIN_ESP_EN);
    gpio_put(PIN_ESP_EN, 0);
    gpio_set_dir(PIN_ESP_EN, GPIO_OUT);
    service_wait(ESP_RESET_LOW_MS);
    gpio_set_dir(PIN_ESP_EN, GPIO_IN);   // soltar: el ESP32 tiene su pull-up en EN
    gpio_disable_pulls(PIN_ESP_EN);
}

typedef enum { FIND_OK, FIND_NO_REPLY, FIND_CTS_BLOCKED } find_result_t;

static bool is_reset_complete(const evt_slot_t *e) {
    return e->len >= 6 && e->data[0] == EVT_CMD_COMPLETE &&
           e->data[3] == (OP_RESET & 0xFF) && e->data[4] == (OP_RESET >> 8);
}

// Manda HCI_Reset al ESP32 hasta que conteste (sin Linux de por medio)
static find_result_t esp32_find(void) {
    static const uint8_t hci_reset[] = { 0x03, 0x0C, 0x00 };
    uint32_t t0 = now_ms(), last_send = 0;
    bool cts_ever = false;

    while (now_ms() - t0 < ESP_FIND_MS) {
        uint32_t now = now_ms();
        if (cts_asserted()) cts_ever = true;
        if ((last_send == 0 || now - last_send >= 400) && uart_tx_idle() && tx_count() == 0) {
            tx_packet(H4_CMD, hci_reset, sizeof(hci_reset), NULL, 0);
            last_send = now | 1;
        }
        tx_drain();
        h4_parse();
        rx_resume_if_needed();
        while (evt_count) {
            bool ok = is_reset_complete(&evt_q[evt_tail]);
            evt_tail = (evt_tail + 1) % EVT_SLOTS;
            evt_count--;
            if (ok) {
                all_state_reset();
                return FIND_OK;
            }
        }
        // Mientras se espera no se cuentan eventos/ACL como trafico de Linux
        acl_tail = acl_head; acl_count = 0;
        service_wait(1);
    }
    return (!cts_fallback && !cts_ever) ? FIND_CTS_BLOCKED : FIND_NO_REPLY;
}

static bool esp32_bring_up(void) {
    for (int pass = 0; pass < 2; pass++) {
        all_state_reset();
        hci_uart_init();
        esp32_reset_pulse();
        dlog("ESP32 reiniciado por GP4 -> EN, buscandolo...");

        find_result_t r = esp32_find();
        if (r == FIND_OK) {
            dlog("ESP32 OK: contesto HCI_Reset%s.", cts_fallback ? " (sin CTS)" : "");
            return true;
        }
        if (r == FIND_CTS_BLOCKED) {
            dlog("CTS nunca se activo (GP2 <- GPIO19 suelto?). Pruebo sin control de flujo...");
            cts_fallback = true;
            continue;
        }
        dlog("El ESP32 no contesto en %d ms. Revisa GPIO5 -> GP1, GP0 -> GPIO18, 5V -> VIN y GND.", ESP_FIND_MS);
        break;
    }
    // Tampoco sin CTS: no era el cable de CTS (ESP32 apagado o sin arrancar)
    cts_fallback = false;
    return false;
}

static void usb_reconnect(void) {
    if (!usb_started) {
        tusb_init();
        usb_started = true;
        return;
    }
    tud_connect();
}

static void do_recovery(const char *why) {
    st_recoveries++;
    dlog("RECUPERACION #%lu: %s", (unsigned long)st_recoveries, why);
    bool was_running = (state == ST_RUN);
    state = ST_RECOVER;
    led_update();

    // Si Linux tenia el adaptador funcionando, se "desenchufa" ya. Si el ESP32
    // ya estaba caido, el USB se queda (diagnostico disponible) hasta que vuelva.
    if (usb_started && was_running) {
        tud_disconnect();
        service_wait(50);
    }

    bool ok = esp32_bring_up();
    state = ok ? ST_RUN : ST_DEAD;
    if (ok) {
        dead_retry_ms = RETRY_MIN_MS;
        dlog("ESP32 recuperado. Reconectando USB: Linux vuelve a configurar el adaptador.");
    } else {
        dead_retry_at = now_ms() + dead_retry_ms;
        dlog("ESP32 sigue sin responder. Reintento en %lu s.", (unsigned long)(dead_retry_ms / 1000));
        dead_retry_ms *= 2;
        if (dead_retry_ms > RETRY_MAX_MS) dead_retry_ms = RETRY_MAX_MS;
    }
    if (!usb_started) {
        usb_reconnect();
    } else if (was_running) {
        service_wait(300);                  // que Linux note la desconexion
        usb_reconnect();
    } else if (ok) {
        tud_disconnect();                   // ESP32 de vuelta: Linux reconfigura todo
        service_wait(300);
        usb_reconnect();
    }
}

//--------------------------------------------------------------------+
// Vigilancia
//--------------------------------------------------------------------+
static void send_probe(void) {
    // Si Linux ya configuro la clase del dispositivo, leerla detecta si el
    // ESP32 se reinicio a escondidas (volveria a 0). Si no, basta con que conteste.
    static uint8_t cmd[3];
    probe_opcode = class_known ? OP_READ_CLASS : OP_READ_LOCAL_VERSION;
    cmd[0] = (uint8_t)(probe_opcode & 0xFF);
    cmd[1] = (uint8_t)(probe_opcode >> 8);
    cmd[2] = 0;
    if (!tx_packet(H4_CMD, cmd, 3, NULL, 0)) return;
    probe_pending = true;
    probe_sent_at = now_ms();
    st_probes++;
}

static void watchdogs(void) {
    if (state != ST_RUN) return;
    uint32_t now = now_ms();

    // 1) Linux espera respuesta y el ESP32 no contesta
    if (cmd_outstanding && now - cmd_last_progress > CMD_TIMEOUT_MS) {
        static char why[64];
        snprintf(why, sizeof(why), "el ESP32 no contesto el comando 0x%04X", cmd_last_opcode);
        request_recovery(why);
        return;
    }

    // 2) Latido sin respuesta
    if (probe_pending) {
        if (now - probe_sent_at > PROBE_TIMEOUT_MS) {
            if (evt_count >= EVT_SLOTS || acl_count >= ACL_SLOTS) {
                // Linux no esta leyendo (Bluetooth apagado): la respuesta esta en
                // la fila, no es culpa del ESP32
                probe_pending = false;
            } else {
                request_recovery("el ESP32 no contesto el latido");
                return;
            }
        } else {
            return;
        }
    }
    if (held_count) held_flush();

    // 3) CTS en alto mucho rato = el ESP32 se esta reiniciando (o colgado)
    if (!cts_fallback) {
        if (!cts_asserted()) {
            if (!cts_high_since) cts_high_since = now | 1;
            else if (now - cts_high_since > CTS_REBOOT_MS) {
                request_recovery("el ESP32 dejo de recibir (CTS en alto): reinicio o cuelgue");
                return;
            }
        } else {
            cts_high_since = 0;
        }
    }

    // 4) Latido periodico si Linux no esta mandando comandos
    if (sbth_ready() && !cmd_outstanding && now - last_cmd_activity > PROBE_EVERY_MS &&
        now - probe_sent_at > PROBE_EVERY_MS) {
        send_probe();
    }
}

static void stats_report(void) {
    static uint32_t last;
    uint32_t now = now_ms();
    if (now - last < STATS_EVERY_MS) return;
    last = now;
    dlog("cmd %lu evt %lu | ACL out %lu in %lu | audio out %lu in %lu (desc %lu) | latidos %lu | recuperaciones %lu | basura %lu | %s%s",
         (unsigned long)st_cmds, (unsigned long)st_evts, (unsigned long)st_acl_out, (unsigned long)st_acl_in,
         (unsigned long)st_sco_out, (unsigned long)st_sco_in, (unsigned long)st_sco_drop,
         (unsigned long)st_probes, (unsigned long)st_recoveries, (unsigned long)st_garbage,
         state == ST_RUN ? "OK" : state == ST_DEAD ? "ESP32 NO RESPONDE" : "...",
         cts_fallback ? " (sin CTS)" : "");
}

//--------------------------------------------------------------------+
// USB montado / desmontado
//--------------------------------------------------------------------+
void tud_mount_cb(void) {
    queues_flush();
    memset(&aclo, 0, sizeof(aclo));
    memset(&scoo, 0, sizeof(scoo));
    cmd_outstanding = 0;
    dlog("USB conectado: Linux ve el adaptador Bluetooth.");
}

void tud_umount_cb(void) {
    queues_flush();
    cmd_outstanding = 0;
}

//--------------------------------------------------------------------+
int main(void) {
    bool wd_reboot = watchdog_enable_caused_reboot();
    led_init();
    led_update();
    dlog("===== Sugar BT Dongle v" FW_VERSION " (RP2040) =====");
    if (wd_reboot) dlog("Aviso: el RP2040 se reinicio por su watchdog.");
    watchdog_enable(WATCHDOG_MS, true);

    bool ok = esp32_bring_up();
    state = ok ? ST_RUN : ST_DEAD;
    if (!ok) dead_retry_at = now_ms() + dead_retry_ms;

    tusb_init();
    usb_started = true;

    while (true) {
        watchdog_update();
        tud_task();
        h4_parse();
        rx_resume_if_needed();
        usb_pump();
        if (aclo.ready) acl_tx_flush();
        sbth_poll();
        tx_drain();
        watchdogs();
        stats_report();
        led_update();
        log_flush_cdc();

        if (recover_requested) {
            recover_requested = false;
            do_recovery(recover_reason);
        } else if (state == ST_DEAD && (int32_t)(now_ms() - dead_retry_at) >= 0) {
            do_recovery("reintento automatico");
        }
    }
}
