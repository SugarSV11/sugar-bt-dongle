# Sugar BT Dongle v4

Adaptador Bluetooth USB casero: un **ESP32** hace de radio y un **RP2040-Zero**
lo presenta a la PC como un adaptador Bluetooth USB normal (driver `btusb`).
No hace falta instalar nada en Linux: BlueZ lo usa como cualquier dongle de tienda.

```
Linux (BlueZ) ──USB──> RP2040-Zero ──UART H4 921600 + RTS/CTS──> ESP32 (radio)
```

## Qué se puede conectar

| Dispositivo | Funciona |
|---|---|
| Controles, teclados, mouse (clásico y BLE) | ✅ probado con teclado BLE "BT5.0 Keyboard" |
| Audífonos y parlantes: música (A2DP) | ✅ probado con TWS26 (AAC) |
| Audífonos: micrófono y llamadas (HFP/HSP, SCO) | ✅ probado con TWS26 (CVSD 8 kHz, calidad telefónica) |
| Celulares, transferencias, etc. | ✅ |
| Varios a la vez | hasta 7 clásicos + 9 BLE + 3 de audio de llamada |

Límites del hardware: el ESP32 es Bluetooth 4.2, así que no hay LE Audio ni
Auracast. Linux no activa el audio de llamada "HD" (mSBC) en adaptadores
genéricos.

## Cableado

| RP2040-Zero | ESP32 DevKit |
|---|---|
| GP0 (TX)  | GPIO18 (RX) |
| GP1 (RX)  | GPIO5 (TX) |
| GP2 (CTS) | GPIO19 (RTS) |
| GP3 (RTS) | GPIO23 (CTS) |
| GP4       | EN |
| 5V        | VIN |
| GND       | GND |

Durante el uso normal **solo el RP2040 va a la PC**. El ESP32 se alimenta del
RP2040: no conectes también su USB.

## LED del RP2040

| Color | Significado |
|---|---|
| azul parpadeando | arrancando, buscando al ESP32 |
| verde | todo bien |
| amarillo | funciona, pero sin control de flujo (revisa GP2 ← GPIO19) |
| morado parpadeando | recuperando al ESP32 |
| rojo parpadeando | el ESP32 no responde (reintenta solo cada 3 a 30 s) |

## Autorrecuperación

El RP2040 vigila al ESP32 todo el tiempo:

- comando de Linux sin respuesta en 1,5 s;
- latido propio cada 2 s cuando no hay tráfico. Si Linux ya configuró el
  adaptador, el latido además detecta si el ESP32 se reinició a escondidas;
- línea CTS en alto más de 300 ms (el ESP32 se está reiniciando);
- evento "Hardware Error" del ESP32.

Si algo falla, reinicia al ESP32 por GP4 → EN, comprueba que contesta y
desconecta y reconecta el USB por software. Linux vuelve a configurar el
adaptador y los dispositivos emparejados se reconectan solos. El RP2040 tiene
además su propio watchdog, y el ESP32 se reinicia solo si se cuelga.

## Diagnóstico

El dongle también aparece como un puerto serie (`/dev/ttyACM*`, "Sugar BT
diagnostico"):

```
./diagnostico.sh
```

Muestra el arranque, las recuperaciones con su motivo y estadísticas cada 10 s.

## Grabar

Los binarios ya compilados están en `firmware/`.

1. **ESP32**: desconéctalo del RP2040 (al menos el cable 5V), conéctalo a la PC
   por su propio USB y corre `./flash_esp32.sh`.
2. **RP2040**: conéctalo con el botón BOOT apretado y corre `./flash_rp2040.sh`.
3. Desconecta el ESP32 de la PC, cablea todo y conecta solo el RP2040.

## Compilar

- **ESP32** (ESP-IDF 6.1 vía PlatformIO): `cd esp32_firmware && pio run`.
  Con Python 3.15 hace falta `PYO3_USE_ABI3_FORWARD_COMPATIBILITY=1` y, en
  Bazzite, compilar desde la ruta real (`/var/home/...`).
- **RP2040** (Pico SDK 2.3 + TinyUSB, usa el SDK y el compilador de
  arduino-pico): `cd rp2040_firmware && ./build.sh`.

## Estructura

- `esp32_firmware/`: controller Bluetooth en modo HCI UART H4 (ESP-IDF).
- `rp2040_firmware/`
  - `main.c`: puente UART ↔ USB, vigilancia, recuperación, LED y diagnóstico.
  - `sugar_bth.c`: driver USB Bluetooth propio para TinyUSB, con el interfaz
    isócrono del audio de llamadas.
  - `usb_descriptors.c`: descriptores USB.
- `respaldo-v3/`: firmware anterior (ESP32 Arduino compilado y su fuente, y el
  `main.c` del RP2040 de la v3 *antes* de sus últimos arreglos).

## Licencia

GPL-3.0-or-later © 2026 SugarSV11. `ws2812.pio` está basado en pico-examples
(BSD-3-Clause, Raspberry Pi).
