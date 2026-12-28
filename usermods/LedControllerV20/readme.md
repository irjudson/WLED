# LedControllerV20

WLED usermod for **LED Controller v2.0** (ESP32-WROOM-32E, four eFuse-switched LED channels,
five INA237 current monitors, a TCA9535 expander, and a J4 connector for a MAX7219 matrix sign).

It is a thin layer over the board library `ledv20`.
The library holds the INA237 driver, the expander handling and the channel safety rules.
It is built in place from the board repository; this usermod holds no copy of it.

## What it does

- Runs the board library in its own 10 ms task, woken early by the expander's interrupt (GPIO34).
- Shows the five INA237 readings (CH1-CH4 and the J4 feed), VSYS, V_LED and the board thermistor in
  WLED's Info panel, with the last safety event.
- Drives the matrix sign on J4: scroll, static and blink modes, speed, intensity, 1-8 modules,
  messages of up to 200 characters, sign on/off.
- Serves the sign page at `/sign`.
- Refuses a WLED button on GPIO0.
- Before every WLED frame, holds the data and clock pins of each channel that is off low, detached
  from their LED bus.
- After a warm reset that finds a channel already lit, makes every WLED frame black until that
  channel is off (see "Warm reset").

## What it does not do

- **It turns no LED channel on.** From a cold start every channel stays off and the strip data
  buffer (U7) stays disabled. Channel switching from WLED is not built yet.
- No MQTT topics of its own. WLED's `<topic>/api` carries the JSON below.
- JSON state changes are not saved by themselves; they are kept when WLED next writes its configuration.

## Warm reset

The expander (U6) keeps its outputs through an ESP32 reset, so a channel can still be on when
WLED starts. The board library then keeps that channel on, and the data buffer's enable (OE_245)
as it was, until the channel draws under 1 A. Meanwhile:

- every WLED frame is black, so the strip is blanked by the WLED bus on its own pins and gets
  nothing else;
- WLED keeps sending frames, even when it is off;
- the data and clock pins of every other channel are held low;
- WLED's Info panel shows "Warm reset: CHn found lit".

Under 1 A the channel goes off, its pins are held low too, and frames are no longer forced black.

## Known gaps

- **A lit channel that cannot be blanked stays on.** The channel goes off only under 1 A. It
  stays on, and WLED's frames stay black, while any of these holds: no WLED bus is on its data
  pin; the bus is shorter than the strip or set to another LED type; OE_245 was high at the
  reset (the board library never lowers it, so U7 passes no data); the strip draws 1 A or more
  when dark. Power the board off to clear it.
- **Bit-banged buses are not detached.** Holding a pin low stops buses that drive it through a
  peripheral (RMT, I2S, SPI, LEDC). A software-SPI bus drives the pin directly, so its black
  frames can still reach an off channel while OE_245 is low.
- **The last frame before SHDN goes low.** A black frame already sent when the channel goes off
  can still reach it if another lit channel keeps OE_245 low.
- Not run on a board yet.

## Hardware it uses

The code takes pins and constants from the board's generated `pins.h` and `board_config.h`.
The table repeats them for reading.

| Use | Pins |
|:---|:---|
| I2C (expander, INA237s) | GPIO21 SDA, GPIO22 SCL, 100 kHz |
| Expander interrupt | GPIO34 |
| Analog senses | GPIO39 VSYS, GPIO32 V_LED, GPIO35 thermistor |
| J4 sign | GPIO23 MOSI, GPIO18 SCK, GPIO15 CS, through a 74AHCT125 |

The sign's buffer is enabled only for the length of each frame, through the expander.
The sign clock is set to the board's limit for J4, 1 MHz.

## Build

The board repository must sit beside this WLED tree.
Copy the env in `platformio_override.sample.ini` into `platformio_override.ini`, then:

```
pio run -e esp32dev_ledv20
```

The env sets `WLED_WATCHDOG_TIMEOUT=3` and `BTNPIN=-1`.
The usermod refuses to compile without them, with `ESP32_DATA_IDLE_HIGH`, or with
`WLED_DISABLE_BROWNOUT_DET`.

Host tests (g++ only):

```
make -C usermods/LedControllerV20/test/host test
```

## JSON

State, under `"LedControllerV20"`:

| Field | Meaning |
|:---|:---|
| `signOn` | sign on (true) or off |
| `matrixMsg` | message, up to 200 characters |
| `matrixMode` | 0 scroll, 1 static, 2 blink |
| `matrixSpeed` | 1-10 ticks of 50 ms per step; 1 is fastest |
| `matrixIntensity` | 0-15 |
| `matrixChips` | 8x8 modules in the chain, 1-8 (read only here; set it in the settings page) |

Example:

```json
{"LedControllerV20": {"signOn": true, "matrixMsg": "HELLO", "matrixMode": 0}}
```

## Not for v1.x boards

LED Controller v1.0 and v1.1 have INA219 monitors and other pins. Use `BFJ_PowerMonitor_MatrixControl`
on v1.0. Never build this usermod for them.
