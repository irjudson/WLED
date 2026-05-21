"""
BFJ_PowerMonitor_MatrixControl — board simulator
Runs the full loop logic (sensor read → safety check → info panel render)
with configurable fake inputs, no hardware required.

Usage:
    uv run python tests/simulate_board.py
    uv run python tests/simulate_board.py --scenario overcurrent
    uv run python tests/simulate_board.py --scenario overtemp
    uv run python tests/simulate_board.py --scenario recovery
    uv run python tests/simulate_board.py --scenario all
    uv run python tests/simulate_board.py --interactive
"""

import math
import time
import argparse
import sys
from dataclasses import dataclass, field
from typing import Optional

# ---- Constants (must match .cpp) --------------------------------------------

INA_ADDRS       = [0x40, 0x41, 0x44, 0x45]
INA_LSB_MA      = 0.2
INA_CAL_VAL     = 4096
INA_CONFIG_VAL  = 0x399F

NTC_B           = 3950.0
NTC_T0_K        = 298.15
NTC_R0          = 10000.0
NTC_RDIV        = 10000.0
ADC_MAX         = 4095.0

DEFAULT_OC_LIMIT_MA  = 3000.0
DEFAULT_OT_LIMIT_C   = 70.0
DEFAULT_INTERVAL_MS  = 500


# ---- Fake hardware layer -----------------------------------------------------

@dataclass
class FakeINA219:
    """Simulates one INA219 sensor returning configurable values."""
    address: int
    present: bool = True
    current_mA: float = 0.0
    bus_voltage_V: float = 12.0

    def current_register(self) -> int:
        """Return the signed 16-bit raw register value the chip would report."""
        raw = round(self.current_mA / INA_LSB_MA)
        return max(-32768, min(32767, raw)) & 0xFFFF

    def bus_voltage_register(self) -> int:
        """Return the raw 16-bit bus voltage register value."""
        counts = round(self.bus_voltage_V / 0.004)
        return (counts & 0x1FFF) << 3


@dataclass
class FakeNTC:
    """Simulates the NTC thermistor + R9 voltage divider on GPIO35."""
    temp_C: float = 25.0

    def adc_raw(self) -> float:
        """Return the ADC reading the ESP32 would see for this temperature."""
        T_K = self.temp_C + 273.15
        r = NTC_R0 * math.exp(NTC_B * (1.0 / T_K - 1.0 / NTC_T0_K))
        return ADC_MAX * r / (r + NTC_RDIV)


# ---- Mirrors the C++ usermod logic -------------------------------------------

@dataclass
class BoardState:
    """Full mirror of BFJPowerMonitorMatrixControl private state."""
    # Config
    oc_limit_mA: float = DEFAULT_OC_LIMIT_MA
    ot_limit_C:  float = DEFAULT_OT_LIMIT_C

    # Sensor readings
    ch_mA:  list[float] = field(default_factory=lambda: [0.0]*4)
    ch_V:   list[float] = field(default_factory=lambda: [0.0]*4)
    ch_ok:  list[bool]  = field(default_factory=lambda: [True]*4)
    temp_C: float = math.nan

    # Safety
    safety_tripped: bool = False

    # WLED brightness (briT in wled.h — 0 = off)
    briT: int = 128

    def read_sensors(self, sensors: list[FakeINA219], ntc: FakeNTC):
        """Mirror inaUpdate() × 4 + readTemp()."""
        for i, sensor in enumerate(sensors):
            self.ch_ok[i] = sensor.present
            if sensor.present:
                # Mirror: ch_mA[i] = raw * INA_LSB_MA
                raw_cur = sensor.current_register()
                signed  = raw_cur if raw_cur < 32768 else raw_cur - 65536
                self.ch_mA[i] = signed * INA_LSB_MA

                # Mirror: ch_V[i] = ((raw >> 3) & 0x1FFF) * 0.004
                raw_bus = sensor.bus_voltage_register()
                self.ch_V[i] = ((raw_bus >> 3) & 0x1FFF) * 0.004

        # Mirror readTemp()
        adc = ntc.adc_raw()
        if adc < 1.0 or adc > 4094.0:
            self.temp_C = math.nan
        else:
            r = NTC_RDIV * adc / (ADC_MAX - adc)
            self.temp_C = 1.0 / (1.0 / NTC_T0_K + math.log(r / NTC_R0) / NTC_B) - 273.15

    def check_safety(self) -> Optional[str]:
        """Mirror checkSafety(). Returns a description of what tripped, or None."""
        fault_reason = None
        for i, mA in enumerate(self.ch_mA):
            if self.ch_ok[i] and mA > self.oc_limit_mA:
                fault_reason = f"CH{i+1} overcurrent ({mA:.0f} mA > {self.oc_limit_mA:.0f} mA limit)"
                break
        if not math.isnan(self.temp_C) and self.temp_C > self.ot_limit_C:
            fault_reason = f"Over-temperature ({self.temp_C:.1f}°C > {self.ot_limit_C:.1f}°C limit)"

        if fault_reason and not self.safety_tripped:
            self.safety_tripped = True
            self.briT = 0          # mirror: briT = 0; stateUpdated(...)
        elif not fault_reason:
            self.safety_tripped = False

        return fault_reason if fault_reason else None

    def info_panel(self) -> dict:
        """Mirror addToJsonInfo() — returns the 'u' dict as WLED would build it."""
        u = {}
        labels = ["CH1 Current", "CH2 Current", "CH3 Current", "CH4 Current"]
        for i, label in enumerate(labels):
            if self.ch_ok[i]:
                u[label] = [round(self.ch_mA[i], 1), " mA"]
            else:
                u[label] = ["N/A"]

        if not math.isnan(self.temp_C):
            u["Board Temp"] = [int(self.temp_C), " °C"]
        else:
            u["Board Temp"] = ["N/A"]

        if self.safety_tripped:
            u["Safety"] = ["SHUTDOWN ACTIVE"]

        return u


# ---- Renderer ----------------------------------------------------------------

PANEL_WIDTH = 52

def render_panel(state: BoardState, title: str = "WLED Info Panel — Usermod"):
    """Render the WLED info panel table to stdout."""
    u = state.info_panel()
    sep = "─" * PANEL_WIDTH

    print(f"\n┌{sep}┐")
    print(f"│  {title:<{PANEL_WIDTH-2}}│")
    print(f"│  briT = {state.briT:<{PANEL_WIDTH-10}}│")
    print(f"├{sep}┤")

    for label, value in u.items():
        if len(value) == 2:
            display = f"{value[0]}{value[1]}"
        else:
            display = str(value[0])
        print(f"│  {label:<22}  {display:>{PANEL_WIDTH-26}}  │")

    print(f"└{sep}┘")


def render_event(msg: str, kind: str = "info"):
    icons = {"info": "ℹ", "warn": "⚠", "fault": "✖", "ok": "✔"}
    print(f"  {icons.get(kind,'·')} {msg}")


# ---- Scenarios ---------------------------------------------------------------

def run_scenario(name: str, steps: list[dict], oc_limit=DEFAULT_OC_LIMIT_MA,
                 ot_limit=DEFAULT_OT_LIMIT_C, delay: float = 0.0):
    """
    Each step dict:
        currents:  list[float]  — mA per channel (default 100 each)
        temp_C:    float        — board temp (default 25)
        present:   list[bool]   — sensor present flags (default all True)
        label:     str          — description printed before this step
    """
    print(f"\n{'═'*56}")
    print(f"  SCENARIO: {name}")
    print(f"{'═'*56}")

    state = BoardState(oc_limit_mA=oc_limit, ot_limit_C=ot_limit)

    for step_num, step in enumerate(steps, 1):
        currents = step.get("currents", [100.0]*4)
        temp     = step.get("temp_C",   25.0)
        present  = step.get("present",  [True]*4)
        label    = step.get("label",    f"Step {step_num}")

        sensors = [
            FakeINA219(address=INA_ADDRS[i], present=present[i],
                       current_mA=currents[i], bus_voltage_V=12.0)
            for i in range(4)
        ]
        ntc = FakeNTC(temp_C=temp)

        print(f"\n  ── Step {step_num}: {label}")

        state.read_sensors(sensors, ntc)
        fault = state.check_safety()

        if fault:
            render_event(f"SAFETY TRIPPED: {fault}", "fault")
        elif state.safety_tripped is False and step_num > 1:
            render_event("Safety cleared — normal operation resumed", "ok")

        render_panel(state, title=f"Step {step_num}: {label}")

        if delay:
            time.sleep(delay)


# ---- Interactive mode --------------------------------------------------------

def interactive():
    print("\n  BFJ PowerMonitor — Interactive Simulation")
    print("  Enter values for each step. Empty line to quit.\n")

    state = BoardState()

    step = 1
    while True:
        print(f"\n  Step {step} — enter sensor values (or blank to quit):")
        try:
            raw = input("    CH1,CH2,CH3,CH4 currents (mA) [100,100,100,100]: ").strip()
            if not raw:
                break
            currents = [float(x) for x in (raw.split(",") + ["100"]*4)[:4]]

            raw = input("    Board temp (°C) [25]: ").strip()
            temp = float(raw) if raw else 25.0
        except (ValueError, EOFError):
            break

        sensors = [FakeINA219(INA_ADDRS[i], True, currents[i], 12.0) for i in range(4)]
        ntc = FakeNTC(temp_C=temp)

        state.read_sensors(sensors, ntc)
        fault = state.check_safety()
        if fault:
            render_event(f"SAFETY TRIPPED: {fault}", "fault")
        render_panel(state, title=f"Step {step}")
        step += 1


# ---- Main --------------------------------------------------------------------

SCENARIOS = {
    "normal": {
        "name": "Normal Operation",
        "steps": [
            {"label": "Light load",    "currents": [120.0, 85.0,  200.0, 50.0],  "temp_C": 28.0},
            {"label": "Medium load",   "currents": [800.0, 650.0, 900.0, 400.0], "temp_C": 35.0},
            {"label": "Heavy load",    "currents": [2000.0,1800.0,2200.0,1500.0],"temp_C": 52.0},
            {"label": "Back to light", "currents": [120.0, 85.0,  200.0, 50.0],  "temp_C": 38.0},
        ],
    },
    "overcurrent": {
        "name": "Overcurrent Trip & Recovery",
        "steps": [
            {"label": "Normal",           "currents": [1000.0]*4,     "temp_C": 30.0},
            {"label": "CH3 spikes",       "currents": [1000.0, 1000.0, 3200.0, 1000.0], "temp_C": 31.0},
            {"label": "Still overcurrent","currents": [1000.0, 1000.0, 3100.0, 1000.0], "temp_C": 32.0},
            {"label": "Fault cleared",    "currents": [1000.0]*4,     "temp_C": 31.0},
            {"label": "Normal again",     "currents": [500.0]*4,      "temp_C": 30.0},
        ],
    },
    "overtemp": {
        "name": "Over-Temperature Trip",
        "steps": [
            {"label": "Cool, normal load",    "currents": [500.0]*4, "temp_C": 40.0},
            {"label": "Warming up",           "currents": [500.0]*4, "temp_C": 58.0},
            {"label": "Approaching limit",    "currents": [500.0]*4, "temp_C": 68.0},
            {"label": "Over-temp threshold",  "currents": [500.0]*4, "temp_C": 71.5},
            {"label": "Still hot",            "currents": [500.0]*4, "temp_C": 70.3},
            {"label": "Cooled down",          "currents": [500.0]*4, "temp_C": 65.0},
        ],
    },
    "missing_sensor": {
        "name": "Sensor Not Responding",
        "steps": [
            {"label": "All sensors OK",     "currents": [400.0]*4, "temp_C": 28.0,
             "present": [True,True,True,True]},
            {"label": "CH2 drops off I2C",  "currents": [400.0]*4, "temp_C": 29.0,
             "present": [True,False,True,True]},
            {"label": "CH2+CH4 missing",    "currents": [400.0]*4, "temp_C": 30.0,
             "present": [True,False,True,False]},
            {"label": "All back",           "currents": [400.0]*4, "temp_C": 29.0,
             "present": [True,True,True,True]},
        ],
    },
    "recovery": {
        "name": "Full Fault → Recovery Sequence",
        "steps": [
            {"label": "Normal",          "currents": [800.0]*4,               "temp_C": 30.0},
            {"label": "CH1 overcurrent", "currents": [3500.0, 800.0]*2,       "temp_C": 31.0},
            {"label": "Fault persists",  "currents": [3200.0, 800.0]*2,       "temp_C": 31.5},
            {"label": "Fault cleared",   "currents": [800.0]*4,               "temp_C": 31.0},
            {"label": "Temp rises too",  "currents": [800.0]*4,               "temp_C": 72.0},
            {"label": "Temp clears",     "currents": [800.0]*4,               "temp_C": 65.0},
            {"label": "All good",        "currents": [500.0]*4,               "temp_C": 35.0},
        ],
    },
}


def main():
    parser = argparse.ArgumentParser(description="BFJ PowerMonitor board simulator")
    parser.add_argument("--scenario", default="all",
                        choices=list(SCENARIOS) + ["all"],
                        help="Which scenario to run (default: all)")
    parser.add_argument("--interactive", action="store_true",
                        help="Enter sensor values manually each step")
    parser.add_argument("--delay", type=float, default=0.0,
                        help="Seconds to pause between steps (default: 0)")
    args = parser.parse_args()

    if args.interactive:
        interactive()
        return

    to_run = list(SCENARIOS.values()) if args.scenario == "all" \
             else [SCENARIOS[args.scenario]]

    for s in to_run:
        run_scenario(s["name"], s["steps"], delay=args.delay)

    print(f"\n{'═'*56}")
    print("  Simulation complete.")
    print(f"{'═'*56}\n")


if __name__ == "__main__":
    main()
