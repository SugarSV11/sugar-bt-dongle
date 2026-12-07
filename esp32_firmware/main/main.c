/*
 * Sugar BT Dongle v4 - ESP32 (firmware de la radio)
 * Copyright (C) 2026 SugarSV11 - GPL-3.0-or-later
 *
 * El ESP32 es SOLO la antena/radio Bluetooth (el "controller"). Todo lo demas
 * (emparejar, audio, controles, perfiles) lo hace Linux con BlueZ, igual que
 * con cualquier adaptador USB de tienda.
 *
 *   Linux (BlueZ) --USB--> RP2040 --UART H4 921600--> ESP32 (este firmware)
 *
 * Cableado (ESP32 <-> RP2040-Zero):
 *   GPIO5  TX  -> GP1 (RX)
 *   GPIO18 RX  <- GP0 (TX)
 *   GPIO19 RTS -> GP2 (CTS)
 *   GPIO23 CTS <- GP3 (RTS)
 *   EN         <- GP4 (el RP2040 reinicia al ESP32 si se cuelga)
 *   VIN        <- 5V,  GND <- GND
 *
 * El controller atiende la UART por si solo (modo HCI UART H4 de ESP-IDF):
 * este programa solo configura los pines y lo enciende. Logs por UART0/USB
 * del devkit a 115200.
 */

#include "esp_log.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "driver/uart.h"
#include "hal/uart_ll.h"
#include "hal/uhci_ll.h"

#define PIN_HCI_TX   5
#define PIN_HCI_RX   18
#define PIN_HCI_RTS  19
#define PIN_HCI_CTS  23
#define UHCI_PORT_NUM 0

static const char *TAG = "sugar-bt";

static const char *reset_reason_str(esp_reset_reason_t r) {
    switch (r) {
    case ESP_RST_POWERON:  return "encendido";
    case ESP_RST_EXT:      return "pin EN (RP2040)";
    case ESP_RST_SW:       return "software";
    case ESP_RST_PANIC:    return "PANIC (crash)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog (se colgo)";
    case ESP_RST_BROWNOUT: return "BROWNOUT (falta energia en VIN)";
    default:               return "otro";
    }
}

static void hci_uart_pins(void) {
    int __DECLARE_RCC_ATOMIC_ENV __attribute__((unused));
    uart_ll_enable_bus_clock(CONFIG_BTDM_CTRL_HCI_UART_NO, true);
    uart_ll_reset_register(CONFIG_BTDM_CTRL_HCI_UART_NO);
    uhci_ll_enable_bus_clock(UHCI_PORT_NUM, true);
    uhci_ll_reset_register(UHCI_PORT_NUM);
    uart_set_pin(CONFIG_BTDM_CTRL_HCI_UART_NO, PIN_HCI_TX, PIN_HCI_RX, PIN_HCI_RTS, PIN_HCI_CTS);
}

void app_main(void) {
    ESP_LOGI(TAG, "Sugar BT Dongle v4 - arranque por: %s", reset_reason_str(esp_reset_reason()));

    // NVS guarda la calibracion de la radio (PHY)
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    hci_uart_pins();

    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    err = esp_bt_controller_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "controller_init fallo: %s -> reinicio", esp_err_to_name(err));
        esp_restart();
    }
    err = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "controller_enable fallo: %s -> reinicio", esp_err_to_name(err));
        esp_restart();
    }

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    ESP_LOGI(TAG, "Listo! Radio BT %02X:%02X:%02X:%02X:%02X:%02X | HCI UART%d TX=%d RX=%d RTS=%d CTS=%d @ %d",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], CONFIG_BTDM_CTRL_HCI_UART_NO,
             PIN_HCI_TX, PIN_HCI_RX, PIN_HCI_RTS, PIN_HCI_CTS, CONFIG_BTDM_CTRL_HCI_UART_BAUDRATE);
    ESP_LOGI(TAG, "Limites: %d clasicos + %d BLE + %d audio de llamada a la vez",
             CONFIG_BTDM_CTRL_BR_EDR_MAX_ACL_CONN, CONFIG_BTDM_CTRL_BLE_MAX_CONN,
             CONFIG_BTDM_CTRL_BR_EDR_MAX_SYNC_CONN);
    // El controller sigue trabajando en sus propias tareas; app_main puede terminar.
}
