"""
BFJ_PowerMonitor_MatrixControl — live TUI simulator

Mirrors the exact C++ logic in real time. Edit any input field and the
WLED info panel updates instantly, including safety trip/recovery.

    uv run python tests/tui_simulator.py
"""

import math
import sys
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from simulate_board import (
    FakeINA219, FakeNTC, BoardState,
    INA_ADDRS, DEFAULT_OC_LIMIT_MA, DEFAULT_OT_LIMIT_C,
)

from textual.app import App, ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal, Vertical, ScrollableContainer
from textual.reactive import reactive
from textual.widgets import Footer, Header, Input, Label, RichLog, Static


# ---- CSS ---------------------------------------------------------------------

CSS = """
Screen {
    background: $surface;
}

#layout {
    height: 1fr;
}

#left {
    width: 32;
    border: solid $primary;
    padding: 0 1;
}

#left Label {
    color: $text-muted;
    margin-top: 1;
}

#left Input {
    margin-bottom: 0;
}

#right {
    width: 1fr;
    border: solid $primary;
    padding: 0 1;
}

#panel-title {
    color: $accent;
    text-style: bold;
    margin-bottom: 1;
}

#panel-table {
    height: auto;
}

.panel-row {
    layout: horizontal;
    height: 1;
}

.panel-label {
    width: 20;
    color: $text-muted;
}

.panel-value {
    width: 1fr;
    text-align: right;
    color: $text;
}

.panel-value.fault {
    color: $error;
    text-style: bold;
}

.panel-value.warn {
    color: $warning;
    text-style: bold;
}

.panel-value.ok {
    color: $success;
}

#bri-row {
    margin-top: 1;
    height: 1;
    layout: horizontal;
}

#bri-label {
    width: 20;
    color: $text-muted;
}

#bri-value {
    width: 1fr;
    text-align: right;
}

#bri-value.on  { color: $success; text-style: bold; }
#bri-value.off { color: $error;   text-style: bold; }

#log-panel {
    height: 8;
    border-top: solid $primary;
    padding: 0 1;
}

#log-title {
    color: $accent;
    text-style: bold;
}

#event-log {
    height: 1fr;
}

.input-group Label {
    margin-top: 1;
}

#limits {
    layout: horizontal;
    height: auto;
    margin-top: 1;
}

#limits Label {
    color: $text-muted;
    margin-top: 1;
    margin-right: 1;
}
"""


# ---- Widgets -----------------------------------------------------------------

class PanelRow(Static):
    """One row of the WLED info panel: label + right-aligned value."""

    def __init__(self, row_id: str, label: str):
        super().__init__("", id=f"row-{row_id}")
        self._label = label
        self._row_id = row_id

    def compose(self) -> ComposeResult:
        yield Label(self._label, classes="panel-label")
        yield Label("—", id=f"val-{self._row_id}", classes="panel-value")

    def set_value(self, text: str, style: str = ""):
        lbl = self.query_one(f"#val-{self._row_id}", Label)
        lbl.update(text)
        lbl.set_classes(f"panel-value {style}".strip())


# ---- App ---------------------------------------------------------------------

class BoardSimulatorApp(App):
    """Live TUI for BFJ_PowerMonitor_MatrixControl."""

    TITLE   = "BFJ PowerMonitor — Interactive Simulator"
    CSS     = CSS
    BINDINGS = [
        Binding("ctrl+c", "quit", "Quit"),
        Binding("ctrl+r", "reset", "Reset values"),
    ]

    # Reactive inputs — changing any one triggers a full redraw
    ch1_mA:  reactive[float] = reactive(100.0)
    ch2_mA:  reactive[float] = reactive(100.0)
    ch3_mA:  reactive[float] = reactive(100.0)
    ch4_mA:  reactive[float] = reactive(100.0)
    temp_C:  reactive[float] = reactive(25.0)
    oc_lim:  reactive[float] = reactive(DEFAULT_OC_LIMIT_MA)
    ot_lim:  reactive[float] = reactive(DEFAULT_OT_LIMIT_C)

    def __init__(self):
        super().__init__()
        self._state = BoardState()

    def compose(self) -> ComposeResult:
        yield Header()

        with Horizontal(id="layout"):
            # ---- Left: input controls ----------------------------------------
            with Vertical(id="left"):
                yield Label("── Sensor Inputs ──────────────")

                for ch, default in [("1", "100"), ("2", "100"),
                                    ("3", "100"), ("4", "100")]:
                    yield Label(f"CH{ch} Current (mA)")
                    yield Input(default, id=f"ch{ch}", type="number",
                                placeholder=f"CH{ch} mA")

                yield Label("Board Temp (°C)")
                yield Input("25", id="temp", type="number",
                            placeholder="°C")

                yield Label("── Safety Limits ──────────────")
                yield Label("OC limit (mA)")
                yield Input(str(int(DEFAULT_OC_LIMIT_MA)), id="oc_lim",
                            type="number")
                yield Label("OT limit (°C)")
                yield Input(str(int(DEFAULT_OT_LIMIT_C)), id="ot_lim",
                            type="number")

            # ---- Right: WLED info panel --------------------------------------
            with Vertical(id="right"):
                yield Label("WLED Info Panel  (/json/info → u)", id="panel-title")

                yield PanelRow("ch1", "CH1 Current")
                yield PanelRow("ch2", "CH2 Current")
                yield PanelRow("ch3", "CH3 Current")
                yield PanelRow("ch4", "CH4 Current")
                yield PanelRow("temp", "Board Temp")
                yield PanelRow("safety", "Safety")

                with Horizontal(id="bri-row"):
                    yield Label("briT  (LED brightness)", id="bri-label")
                    yield Label("128  ON", id="bri-value", classes="on")

        # ---- Bottom: event log -----------------------------------------------
        with Vertical(id="log-panel"):
            yield Label("Event Log", id="log-title")
            yield RichLog(id="event-log", highlight=True, markup=True,
                          wrap=True)

        yield Footer()

    def on_mount(self) -> None:
        self._log("Simulator started — edit any field to update the panel")
        self._refresh_panel()

    # ---- Input handlers ------------------------------------------------------

    def on_input_changed(self, event: Input.Changed) -> None:
        try:
            val = float(event.value)
        except ValueError:
            return

        match event.input.id:
            case "ch1":    self.ch1_mA = val
            case "ch2":    self.ch2_mA = val
            case "ch3":    self.ch3_mA = val
            case "ch4":    self.ch4_mA = val
            case "temp":   self.temp_C = val
            case "oc_lim": self.oc_lim = val
            case "ot_lim": self.ot_lim = val

    # Textual calls watch_* when a reactive changes
    def watch_ch1_mA(self, _):  self._refresh_panel()
    def watch_ch2_mA(self, _):  self._refresh_panel()
    def watch_ch3_mA(self, _):  self._refresh_panel()
    def watch_ch4_mA(self, _):  self._refresh_panel()
    def watch_temp_C(self, _):  self._refresh_panel()
    def watch_oc_lim(self, _):  self._refresh_panel()
    def watch_ot_lim(self, _):  self._refresh_panel()

    # ---- Core logic ----------------------------------------------------------

    def _refresh_panel(self) -> None:
        """Run one full loop() cycle and update every panel widget."""
        was_tripped = self._state.safety_tripped
        was_bri     = self._state.briT

        # Mirror loop(): read_sensors → check_safety
        self._state.oc_limit_mA = self.oc_lim
        self._state.ot_limit_C  = self.ot_lim

        sensors = [
            FakeINA219(INA_ADDRS[i], True,
                       [self.ch1_mA, self.ch2_mA,
                        self.ch3_mA, self.ch4_mA][i], 12.0)
            for i in range(4)
        ]
        self._state.read_sensors(sensors, FakeNTC(self.temp_C))
        fault_reason = self._state.check_safety()

        # Log state transitions
        if fault_reason and not was_tripped:
            self._log(f"[bold red]✖ TRIP: {fault_reason}[/]")
        elif was_tripped and not self._state.safety_tripped:
            self._log("[bold green]✔ Safety cleared — fault condition gone[/]")
        if was_bri != self._state.briT:
            if self._state.briT == 0:
                self._log("[red]  → briT set to 0 (LEDs off)[/]")

        # Update panel rows
        ch_vals = [self.ch1_mA, self.ch2_mA, self.ch3_mA, self.ch4_mA]
        for i in range(4):
            row = self.query_one(f"#row-ch{i+1}", PanelRow)
            mA  = ch_vals[i]
            pct = mA / self.oc_lim * 100
            if mA > self.oc_lim:
                style, icon = "fault", "⚡"
            elif pct > 90:
                style, icon = "warn",  "▲"
            else:
                style, icon = "ok",    ""
            row.set_value(f"{mA:.1f} mA  {icon}", style)

        # Temperature row
        temp_row = self.query_one("#row-temp", PanelRow)
        t = self._state.temp_C
        if math.isnan(t):
            temp_row.set_value("N/A", "warn")
        else:
            style = "fault" if t > self.ot_lim else ("warn" if t > self.ot_lim - 5 else "ok")
            temp_row.set_value(f"{int(t)} °C", style)

        # Safety row
        safety_row = self.query_one("#row-safety", PanelRow)
        if self._state.safety_tripped:
            safety_row.set_value("SHUTDOWN ACTIVE  ⛔", "fault")
        else:
            safety_row.set_value("OK  ✔", "ok")

        # briT
        bri = self.query_one("#bri-value", Label)
        if self._state.briT > 0:
            bri.update(f"{self._state.briT}  ON")
            bri.set_classes("on")
        else:
            bri.update("0  OFF (safety shutdown)")
            bri.set_classes("off")

    def _log(self, msg: str) -> None:
        log = self.query_one("#event-log", RichLog)
        ts  = datetime.now().strftime("%H:%M:%S")
        log.write(f"[dim]{ts}[/]  {msg}")

    def action_reset(self) -> None:
        """Reset all inputs to defaults."""
        defaults = {"ch1": "100", "ch2": "100", "ch3": "100", "ch4": "100",
                    "temp": "25", "oc_lim": str(int(DEFAULT_OC_LIMIT_MA)),
                    "ot_lim": str(int(DEFAULT_OT_LIMIT_C))}
        for id_, val in defaults.items():
            self.query_one(f"#{id_}", Input).value = val
        self._state = BoardState()
        self._log("Reset to defaults")


if __name__ == "__main__":
    BoardSimulatorApp().run()
