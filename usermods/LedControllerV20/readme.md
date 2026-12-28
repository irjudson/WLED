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
  channel is off, and turns it off after a set time if it never draws under 1 A (see "Warm reset").

## What it does not do

- **It turns no LED channel on.** From a cold start every channel stays off and the strip data
  buffer (U7) stays disabled. Channel switching from WLED is not built yet.
- No MQTT topics of its own. WLED's `<topic>/api` carries the JSON below.
- JSON state changes are not saved by themselves; they are kept when WLED next writes its configuration.

## Warm reset

The expander (U6) keeps its outputs through an ESP32 reset, so a channel can still be on when
WLED starts. The board library then keeps that channel on, and the data buffer's enable (OE_245)
as it was, until the channel draws under 1 A, or until the force-off time has passed. Meanwhile:

- every WLED frame is black, so the strip is blanked by the WLED bus on its own pins and gets
  nothing else;
- WLED keeps sending frames, even when it is off;
- the data and clock pins of every other channel are held low;
- WLED's Info panel shows "Warm reset: CHn found lit: frames black until under 1 A, at most T s".

Under 1 A the channel goes off, its pins are held low too, and frames are no longer forced black.

If the channel still draws 1 A or more when the force-off time has passed, it goes off anyway, by
the same off path: its pins are held low, OE_245 goes high once no channel is on, and frames are no
longer forced black. The Info panel then shows "Warm reset: CHn forced off after T s". The time
runs from the moment the board library reads U6 in setup(), one clock for every channel found
lit: those still at 1 A or more when it runs out go off on the same 10 ms tick.

If U6 does not take that turn-off (an I2C error), every channel is marked off with the I2C fault,
SHDN low is retried every 10 ms until U6 answers, and the Info panel shows the I2C fault, not
"forced off".

**The force-off time** is the setting `warmOffS` on the usermod settings page: 1 to 600 s,
default 10 s.

- The board spec gives no time. DEFECT_REGISTER F6 and F11 (lines 6938-6941, 7071-7074) say to
  wait for under 1 A, with no limit.
- The 10 s default has no basis in measured or specified data. It is a choice. The bench check
  that would measure how long a strip takes to go dark after a warm reset (REVISION_PROPOSAL
  section 7, step 5, "Hang and reset", lines 943-947) has not been run.
- What a turn-off at 1 A or more costs, from the spec. F11 waits for under 1 A to remove the
  SHDN-off excursion (DEFECT_REGISTER 7071-7074). When a channel opens under load, the strip
  cable drives the INA inputs (INA228 in the register's text) below ground: -0.53 to -0.75 V
  for 2 to 20 us, against a -0.3 V rating; one trigger listed is SHDN low under 4-5 A at 5 V on
  2 m of lead or more (DEFECT_REGISTER 6524-6532). At 5 V the output stays above ground under
  about 2.0 A on 5 m of lead, 1.4 A on 10 m (7072-7073). The register closes this with the
  47 ohm input resistors (pin current inside 5 mA), F11's blank-before-off and the I_OL-minimum cap, and
  accepts the voltage exceedance (7209-7212). The force-off gives up the blank-before-off part
  for that one turn-off. Whether repeated excursions harm the INA is not known (7292-7294).

## Known gaps

- **A lit channel that cannot be blanked stays on until the force-off time.** It is not
  blanked, and stays at 1 A or more, while any of these holds: no WLED bus is on its data pin;
  the bus is shorter than the strip or set to another LED type; OE_245 was high at the reset
  (the board library never lowers it, so U7 passes no data); the strip draws 1 A or more when
  dark. Until the time has passed, the channel stays lit and WLED's frames stay black; then it
  is switched off at 1 A or more (see "Warm reset").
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

The settings page also holds `warmOffS`, the warm-reset force-off time (1-600 s, default 10 s).

Example:

```json
{"LedControllerV20": {"signOn": true, "matrixMsg": "HELLO", "matrixMode": 0}}
```

## Not for v1.x boards

LED Controller v1.0 and v1.1 have INA219 monitors and other pins. Use `BFJ_PowerMonitor_MatrixControl`
on v1.0. Never build this usermod for them.
