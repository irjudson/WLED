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

## What it does not do

- **It turns no LED channel on.** From a cold start every channel stays off and the strip data
  buffer (U7) stays disabled. After a warm reset this is not so: see "Known gaps". Channel
  switching from WLED is not built yet.
- No MQTT topics of its own. WLED's `<topic>/api` carries the JSON below.
- JSON state changes are not saved by themselves; they are kept when WLED next writes its configuration.

## Known gaps

- **Warm reset with a channel already lit.** If the ESP32 resets while U6 stays powered and a
  channel is on (for example after the bring-up console), ledv20 adopts that channel as on and
  keeps OE_245 as it read it. It turns the channel off only when its current falls below the
  off threshold. WLED's default LED bus pin on the ESP32 is GPIO16, CH1's data pin, so WLED
  frames can reach a lit strip through U7. F15 calls for each lit channel to be blanked on a
  warm reset; that is not built yet. Do not flash this usermod onto a board with a lit channel
  until it is.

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
