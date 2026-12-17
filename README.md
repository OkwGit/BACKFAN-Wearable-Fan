# BACKFAN

A fan on your back that turns on when you shake hands.

DIGF-3010 Advanced Wearable Electronics, Fall 2026, OCAD University.

![schematic](schematic/BACKFAN_schematic.png)

## How it works

The glove has a conductive thread patch on the palm connected to ESP32 touch pin GPIO4. A conductive fabric wrist strap sits on the skin and goes to ESP32 GND. The ESP32 just sends the raw touch value over ESP-NOW every 20ms.

The ESP8266 on the back reads that, decides if it's a handshake, and drives a 30A ESC with servo PWM. The ESC runs a 2212 920KV brushless motor (salvaged from an old drone) with a 1045 prop, on a 4S LiPo.

Demo version:

- hold the handshake for 2s, fan ramps up to 40% (1400us)
- runs 8s max, then ramps down by itself
- let go and shake again while it's spinning = stop right away
- after it stops you need to let go and wait 1s before the next one

If the ESP8266 loses the glove for 1s it stops the motor. Throttle is capped at 1450us in code.

## Wiring

Glove and back unit use the same power setup: 1S battery → TP4056 → 1N4001 → 3V3 on the board.

Glove (ESP32):
- touch patch → GPIO4
- wrist strap → GND

Back (ESP8266):
- GPIO5 (D1) → ESC signal
- GND → ESC signal ground
- ESC red wire not connected
- 4S LiPo → XT60 → ESC
- ESC → motor with bullet connectors

Full schematic in [schematic/BACKFAN.pdf](schematic/BACKFAN.pdf), parts in [docs/BACKFAN_parts_list.md](docs/BACKFAN_parts_list.md).

## Files

```
firmware/glove_raw_sender_esp32/        glove code (ESP32)
firmware/handshake_esc_demo_esp8266/    back unit code (ESP8266)
schematic/                              KiCad file, PDF, PNG
docs/BACKFAN_parts_list.md              parts list
```

## Upload

Arduino IDE 2.x. Both boards use CH340, install the driver if the port doesn't show up.

- Glove: board package "esp32 by Espressif" (3.x), board **ESP32 Dev Module**
- Back: board package "esp8266 by ESP8266 Community", board **Generic ESP8266 Module**

Serial monitor at 115200 on both.

Touch values are different for every glove. Open the glove serial monitor, check the `touch:` number with and without your hand on it, then change `GRIP_BELOW` / `RELEASE_ABOVE` in the ESP8266 code to something in between.

## Before you power it

- take the prop off for the first test and hold the motor down
- power the ESP8266 first, then plug in the 4S. wait for the 8s arming (slow blink) before touching anything
- if something goes wrong with USB plugged in, type `K` in the ESP8266 serial monitor to stop the motor
