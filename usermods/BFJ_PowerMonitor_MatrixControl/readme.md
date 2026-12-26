# BFJ_PowerMonitor_MatrixControl

Power monitor and MAX7219 matrix sign usermod for **LED Controller v1.0**.
Hardware, from the header of `BFJ_PowerMonitor_MatrixControl.cpp` (lines 5-7 and 9-30):

- four INA219 current monitors on I2C, at 0x40, 0x41, 0x44 and 0x45;
- an NTC on GPIO35, with B = 3950;
- a MAX7219 matrix sign, bit-banged on GPIO32 (DIN), GPIO33 (CLK) and GPIO27 (CS).

## v1.x only; never on v2.0

Frozen 2026-12-26. It stays for boards already built, and gets no new features.

Reasons:

- It writes the INA219 configuration `0x399F` to register 0h (`INA_CONFIG_VAL`, line 15).
  LED Controller v2.0 has INA237 monitors. On the INA237 that value sets ADCRANGE 1 and a
  460 ms conversion delay (TI SBOSA20A, Table 7-5).
- It drives GPIO32 and GPIO27 as sign lines (lines 27-29).
  On v2.0, GPIO32 is the LED supply voltage sense and GPIO27 is channel 2's clock line.
- Its NTC constant is B = 3950 (line 21). The v2.0 thermistor is B = 3380.

LED Controller v2.0 uses the `LedControllerV20` usermod in this tree.
