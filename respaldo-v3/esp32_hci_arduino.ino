#line 1 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
/*
 * ESP32 classic -> Controller Bluetooth puro para el Sugar BT Dongle (Arduino IDE)
 *
 * Arduino trae el BT compilado en modo VHCI (interno), asi que este sketch
 * hace el puente: controller BT <-> VHCI <-> UART H4 <-> RP2040 <-> USB <-> BlueZ
 *
 * Placa: "ESP32 Dev Module"
 *
 * UART2 @ 921600, flow control RTS/CTS:
 *   TX  = GPIO5   -> RP2040 GP1 (RX)
 *   RX  = GPIO18  <- RP2040 GP0 (TX)
 *   RTS = GPIO19  -> RP2040 GP2 (CTS)
 *   CTS = GPIO23  <- RP2040 GP3 (RTS)
 *
 * Los logs salen por Serial (USB del devkit) a 115200.
 */

#include <Arduino.h>
#include "esp_bt.h"

#define HCI_BAUD     921600
#define HCI_PIN_TX   5
#define HCI_PIN_RX   18
#define HCI_PIN_RTS  19
#define HCI_PIN_CTS  23

#define H4_CMD  0x01
#define H4_ACL  0x02
#define H4_SCO  0x03
#define H4_EVT  0x04

#define PKT_MAX (1 + 4 + 1024)

HardwareSerial HCI(2);

// Sin esto, Arduino libera la memoria del Bluetooth al arrancar
#line 37 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
 extern "C" bool btInUse();
#line 42 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
static void vhci_send_available(void);
#line 44 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
static int vhci_recv(uint8_t *data, uint16_t len);
#line 62 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
static void send_to_controller(void);
#line 69 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
static void reset_parser(void);
#line 75 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
static void h4_feed(uint8_t b);
#line 104 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
void setup();
#line 134 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
void loop();
#line 37 "/var/home/SugarSV/Escritorio/esp32_hci_arduino/esp32_hci_arduino.ino"
extern "C" bool btInUse() { return true; }

//--------------------------------------------------------------------+
// Controller -> RP2040 (eventos y ACL; VHCI ya trae el byte H4 delante)
//--------------------------------------------------------------------+
static void vhci_send_available(void) {}

static int vhci_recv(uint8_t *data, uint16_t len) {
  HCI.write(data, len);
  return 0;
}

static esp_vhci_host_callback_t vhci_cb = {
  vhci_send_available,
  vhci_recv
};

//--------------------------------------------------------------------+
// RP2040 -> Controller (parser H4: comandos y ACL)
//--------------------------------------------------------------------+
static uint8_t  pkt[PKT_MAX];
static uint16_t pkt_pos = 0;
static uint16_t pkt_need = 0;   // bytes totales esperados (0 = aun no se sabe)
static uint8_t  hdr_len = 0;

static void send_to_controller(void) {
  while (!esp_vhci_host_check_send_available()) {
    delay(1);
  }
  esp_vhci_host_send_packet(pkt, pkt_pos);
}

static void reset_parser(void) {
  pkt_pos = 0;
  pkt_need = 0;
  hdr_len = 0;
}

static void h4_feed(uint8_t b) {
  if (pkt_pos == 0) {
    if (b == H4_CMD)      hdr_len = 3;  // opcode(2) + len(1)
    else if (b == H4_ACL) hdr_len = 4;  // handle(2) + len(2)
    else if (b == H4_SCO) hdr_len = 3;  // handle(2) + len(1)
    else return;                        // basura: seguir buscando inicio
    pkt[pkt_pos++] = b;
    return;
  }

  if (pkt_pos < PKT_MAX) pkt[pkt_pos] = b;
  pkt_pos++;

  if (pkt_need == 0 && pkt_pos == 1 + hdr_len) {
    uint16_t plen;
    if (pkt[0] == H4_ACL) plen = pkt[3] | (pkt[4] << 8);
    else                  plen = pkt[3];
    pkt_need = 1 + hdr_len + plen;
  }

  if (pkt_need && pkt_pos >= pkt_need) {
    if (pkt_pos <= PKT_MAX && pkt[0] != H4_SCO) {
      send_to_controller();
    }
    reset_parser();
  }
}

//--------------------------------------------------------------------+
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("\n[Sugar BT] Arrancando controller...");

  HCI.setRxBufferSize(4096);
  HCI.setTxBufferSize(4096);
  HCI.begin(HCI_BAUD, SERIAL_8N1, HCI_PIN_RX, HCI_PIN_TX);
  HCI.setPins(HCI_PIN_RX, HCI_PIN_TX, HCI_PIN_CTS, HCI_PIN_RTS);
  HCI.setHwFlowCtrlMode(UART_HW_FLOWCTRL_CTS_RTS, 64);

  esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  esp_err_t err = esp_bt_controller_init(&cfg);
  if (err != ESP_OK) {
    Serial.printf("[Sugar BT] controller_init fallo: %s\n", esp_err_to_name(err));
    return;
  }

  err = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
  if (err != ESP_OK) {
    Serial.printf("[Sugar BT] controller_enable fallo: %s\n", esp_err_to_name(err));
    return;
  }

  esp_vhci_host_register_callback(&vhci_cb);

  Serial.printf("[Sugar BT] Listo! HCI UART2 TX=%d RX=%d RTS=%d CTS=%d @ %d\n",
                HCI_PIN_TX, HCI_PIN_RX, HCI_PIN_RTS, HCI_PIN_CTS, HCI_BAUD);
}

void loop() {
  while (HCI.available()) {
    h4_feed((uint8_t)HCI.read());
  }
  delay(1);
}

