/*
 * Sugar BT Dongle v4 - driver USB "Bluetooth Primary Controller" para TinyUSB
 * Copyright (C) 2026 SugarSV11 - GPL-3.0-or-later
 *
 * Igual que un adaptador Bluetooth USB de tienda (clase E0/01/01, driver
 * btusb de Linux), incluido el interfaz isocrono para el audio de llamadas
 * (SCO), que el driver BTH de TinyUSB no implementa.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

// ---- Lo que el driver llama (lo implementa main.c) ----

// Comando HCI completo (opcode + len + parametros, sin el byte H4).
void sbth_hci_cmd_cb(const uint8_t *cmd, uint16_t len);

// Datos ACL de Linux. Devuelve cuantos bytes acepto; si acepta menos de
// len, el driver guarda el resto y deja de pedir datos (NAK) hasta que
// sbth_poll() logre entregarlos.
uint16_t sbth_acl_out_cb(const uint8_t *data, uint16_t len);

// Bytes de audio SCO de Linux (flujo continuo, un paquete puede venir
// repartido entre varios frames de 1 ms).
void sbth_sco_out_cb(const uint8_t *data, uint16_t len);

// Pide hasta max bytes de audio SCO para el siguiente frame de 1 ms.
uint16_t sbth_sco_in_fill_cb(uint8_t *buf, uint16_t max);

void sbth_evt_sent_cb(void);
void sbth_acl_sent_cb(void);
void sbth_sco_alt_cb(uint8_t alt);   // Linux cambio el ancho de banda de audio

// ---- Lo que main.c llama ----
bool    sbth_evt_send(const uint8_t *evt, uint16_t len);   // false = ocupado
bool    sbth_acl_send(const uint8_t *acl, uint16_t len);   // false = ocupado
void    sbth_poll(void);                                   // reintentar ACL retenido
uint8_t sbth_sco_alt(void);
bool    sbth_ready(void);
