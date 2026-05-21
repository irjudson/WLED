"""
WLED Simulator Server
Serves the real WLED web UI connected to a fake ESP32 backend.
Sensor values are driven by the /sim control page (open alongside the main UI).

    uv run python tests/wled_sim_server.py
    # then open:
    #   http://localhost:5000        ← WLED UI (the real one)
    #   http://localhost:5000/sim    ← sensor control panel
"""

import asyncio
import json
import math
import sys
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).parent))
from simulate_board import FakeINA219, FakeNTC, BoardState, INA_ADDRS

# ---- Matrix sign engine (mirrors C++ FONT5x7 + scroll logic) -----------------

# Column-encoded 5×7 font for ASCII 0x20 (' ') – 0x7E ('~').
# Each tuple: 5 column bytes. Bit 0 = row 0 (top), bit 6 = row 6 (bottom).
_FONT5x7: list[tuple[int, ...]] = [
    (0x00,0x00,0x00,0x00,0x00),(0x00,0x00,0x5F,0x00,0x00),(0x00,0x07,0x00,0x07,0x00),
    (0x14,0x7F,0x14,0x7F,0x14),(0x24,0x2A,0x7F,0x2A,0x12),(0x23,0x13,0x08,0x64,0x62),
    (0x36,0x49,0x55,0x22,0x50),(0x00,0x05,0x03,0x00,0x00),(0x00,0x1C,0x22,0x41,0x00),
    (0x00,0x41,0x22,0x1C,0x00),(0x14,0x08,0x3E,0x08,0x14),(0x08,0x08,0x3E,0x08,0x08),
    (0x00,0x50,0x30,0x00,0x00),(0x08,0x08,0x08,0x08,0x08),(0x00,0x60,0x60,0x00,0x00),
    (0x20,0x10,0x08,0x04,0x02),(0x3E,0x51,0x49,0x45,0x3E),(0x00,0x42,0x7F,0x40,0x00),
    (0x42,0x61,0x51,0x49,0x46),(0x21,0x41,0x45,0x4B,0x31),(0x18,0x14,0x12,0x7F,0x10),
    (0x27,0x45,0x45,0x45,0x39),(0x3C,0x4A,0x49,0x49,0x30),(0x01,0x71,0x09,0x05,0x03),
    (0x36,0x49,0x49,0x49,0x36),(0x06,0x49,0x49,0x29,0x1E),(0x00,0x36,0x36,0x00,0x00),
    (0x00,0x56,0x36,0x00,0x00),(0x08,0x14,0x22,0x41,0x00),(0x14,0x14,0x14,0x14,0x14),
    (0x00,0x41,0x22,0x14,0x08),(0x02,0x01,0x51,0x09,0x06),(0x32,0x49,0x79,0x41,0x3E),
    (0x7E,0x11,0x11,0x11,0x7E),(0x7F,0x49,0x49,0x49,0x36),(0x3E,0x41,0x41,0x41,0x22),
    (0x7F,0x41,0x41,0x22,0x1C),(0x7F,0x49,0x49,0x49,0x41),(0x7F,0x09,0x09,0x09,0x01),
    (0x3E,0x41,0x49,0x49,0x7A),(0x7F,0x08,0x08,0x08,0x7F),(0x00,0x41,0x7F,0x41,0x00),
    (0x20,0x40,0x41,0x3F,0x01),(0x7F,0x08,0x14,0x22,0x41),(0x7F,0x40,0x40,0x40,0x40),
    (0x7F,0x02,0x04,0x02,0x7F),(0x7F,0x04,0x08,0x10,0x7F),(0x3E,0x41,0x41,0x41,0x3E),
    (0x7F,0x09,0x09,0x09,0x06),(0x3E,0x41,0x51,0x21,0x5E),(0x7F,0x09,0x19,0x29,0x46),
    (0x46,0x49,0x49,0x49,0x31),(0x01,0x01,0x7F,0x01,0x01),(0x3F,0x40,0x40,0x40,0x3F),
    (0x1F,0x20,0x40,0x20,0x1F),(0x3F,0x40,0x38,0x40,0x3F),(0x63,0x14,0x08,0x14,0x63),
    (0x07,0x08,0x70,0x08,0x07),(0x61,0x51,0x49,0x45,0x43),(0x00,0x7F,0x41,0x41,0x00),
    (0x02,0x04,0x08,0x10,0x20),(0x00,0x41,0x41,0x7F,0x00),(0x04,0x02,0x01,0x02,0x04),
    (0x40,0x40,0x40,0x40,0x40),(0x00,0x01,0x02,0x04,0x00),(0x20,0x54,0x54,0x54,0x78),
    (0x7F,0x48,0x44,0x44,0x38),(0x38,0x44,0x44,0x44,0x20),(0x38,0x44,0x44,0x48,0x7F),
    (0x38,0x54,0x54,0x54,0x18),(0x08,0x7E,0x09,0x01,0x02),(0x0C,0x52,0x52,0x52,0x3E),
    (0x7F,0x08,0x04,0x04,0x78),(0x00,0x44,0x7D,0x40,0x00),(0x20,0x40,0x44,0x3D,0x00),
    (0x7F,0x10,0x28,0x44,0x00),(0x00,0x41,0x7F,0x40,0x00),(0x7C,0x04,0x18,0x04,0x7C),
    (0x7C,0x08,0x04,0x04,0x78),(0x38,0x44,0x44,0x44,0x38),(0x7C,0x14,0x14,0x14,0x08),
    (0x08,0x14,0x14,0x18,0x7C),(0x7C,0x08,0x04,0x04,0x08),(0x48,0x54,0x54,0x54,0x20),
    (0x04,0x3F,0x44,0x40,0x40),(0x3C,0x40,0x40,0x40,0x7C),(0x1C,0x20,0x40,0x20,0x1C),
    (0x3C,0x40,0x30,0x40,0x3C),(0x44,0x28,0x10,0x28,0x44),(0x0C,0x50,0x50,0x50,0x3C),
    (0x44,0x64,0x54,0x4C,0x44),(0x00,0x08,0x36,0x41,0x00),(0x00,0x00,0x7F,0x00,0x00),
    (0x00,0x41,0x36,0x08,0x00),(0x08,0x04,0x08,0x04,0x08),
]  # 95 entries: ' ' (0x20) through '~' (0x7E)


def _matrix_render(msg: str, chips: int, mode: int) -> tuple[bytearray, int, int]:
    """Render msg into a scroll buffer. Returns (buf, length, initial_scroll_pos)."""
    display_cols = min(chips * 8, 64)
    buf = bytearray(display_cols)   # blank lead-in
    for ch in msg[:64]:
        code = ord(ch)
        if code < 0x20 or code > 0x7E:
            code = 0x3F  # '?'
        buf.extend(_FONT5x7[code - 0x20])
        buf.append(0)   # 1-pixel inter-char gap
        if len(buf) >= 512:
            break
    buf = buf[:512]
    # Non-scroll modes park at text start (past the lead-in blanks)
    pos = min(display_cols, len(buf) - 1) if mode != 0 and len(buf) > display_cols else 0
    return buf, len(buf), pos

import uvicorn
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

# ---- Paths -------------------------------------------------------------------

REPO_ROOT    = Path(__file__).parent.parent
DATA_DIR     = REPO_ROOT / "wled00" / "data"
USERMOD_DIR  = REPO_ROOT / "usermods" / "BFJ_PowerMonitor_MatrixControl"

# ---- Shared simulation state (single instance for all connections) -----------

# ---- Auto-cycle scenario steps -----------------------------------------------
# Each step: (label, [ch1_mA, ch2_mA, ch3_mA, ch4_mA], temp_C, hold_secs)
# Currents are per-channel targets; each channel drifts independently around them.

CYCLE_STEPS = [
    ("Light load",          [ 120,   85,  200,   50],  28.0,  5),
    ("Medium load",         [ 800,  650,  900,  400],  35.0,  5),
    ("Heavy load",          [2200, 1800, 2400, 1600],  52.0,  5),
    ("Approaching OC",      [2800, 2700, 2850, 2600],  58.0,  5),
    ("CH3 overcurrent trip",[2800, 2700, 3200, 2600],  59.0,  5),
    ("Still tripped",       [2800, 2700, 3050, 2600],  60.0,  4),
    ("OC cleared",          [1000,  900, 1100,  800],  55.0,  5),
    ("Temp rising",         [ 600,  500,  700,  400],  63.0,  4),
    ("Approaching OT",      [ 600,  500,  700,  400],  68.0,  4),
    ("Over-temp trip",      [ 600,  500,  700,  400],  71.5,  5),
    ("Still hot",           [ 600,  500,  700,  400],  70.8,  4),
    ("Cooling down",        [ 400,  350,  450,  300],  64.0,  4),
    ("Back to normal",      [ 300,  220,  380,  150],  38.0,  5),
]

# Per-channel sine wave params for independent drift (angular frequency, phase offset)
# Frequencies chosen to be incommensurate so channels never synchronize.
_TICK_INTERVAL = 0.1   # seconds per tick
_CH_DRIFT_AMP  = 0.14  # ±14% of target per channel
_CH_OMEGA      = [2*math.pi / (t * (1/_TICK_INTERVAL))
                  for t in [3.1, 2.3, 4.7, 1.9]]   # period in seconds
_CH_PHASE0     = [0.0, 1.05, 2.51, 4.19]            # starting phase per channel


class SimState:
    def __init__(self):
        self.ch_mA    = [100.0, 100.0, 100.0, 100.0]
        self.temp_C   = 25.0
        self.oc_limit = 3000.0
        self.ot_limit = 70.0
        self._board   = BoardState()
        self._ws_clients: list[WebSocket] = []
        # Auto-cycle state
        self.auto_cycle  = True
        self._step_idx   = 0
        self._step_ticks = 0
        self._total_ticks = 0   # monotonic tick counter for continuous waveforms
        self._recompute()
        # Matrix sign state
        self.mat_msg     = "HELLO"
        self.mat_mode    = 0   # 0=scroll, 1=static, 2=blink
        self.mat_speed   = 3   # ticks per pixel shift (scroll) or per toggle (blink)
        self.mat_chips   = 4
        self._scroll_buf  = bytearray()
        self._scroll_len  = 0
        self._scroll_pos  = 0
        self._scroll_tick = 0
        self._blink_tick  = 0
        self._blink_on    = True
        self._mat_fb: list[list[int]] = [[0] * 4 for _ in range(8)]
        self._mat_dirty   = True
        self._init_matrix()

    @property
    def cycle_label(self) -> str:
        return CYCLE_STEPS[self._step_idx][0]

    def tick_cycle(self):
        """Advance auto-cycle by one tick; apply independent per-channel drift."""
        if not self.auto_cycle:
            return
        self._total_ticks += 1
        _, ch_targets, temp_C, hold_secs = CYCLE_STEPS[self._step_idx]
        # Each channel varies sinusoidally around its target at its own frequency
        for i in range(4):
            t      = self._total_ticks
            phase  = _CH_PHASE0[i] + _CH_OMEGA[i] * t
            drift  = _CH_DRIFT_AMP * ch_targets[i] * math.sin(phase)
            self.ch_mA[i] = max(0.0, ch_targets[i] + drift)
        self.temp_C = temp_C
        self._step_ticks += 1
        if self._step_ticks >= int(hold_secs / _TICK_INTERVAL):
            self._step_idx   = (self._step_idx + 1) % len(CYCLE_STEPS)
            self._step_ticks = 0
            self._board.safety_tripped = False
            self._board.briT = 128
        self._update_matrix()

    def _init_matrix(self):
        self._scroll_buf, self._scroll_len, self._scroll_pos = \
            _matrix_render(self.mat_msg, self.mat_chips, self.mat_mode)
        self._scroll_tick = 0
        self._blink_tick  = 0
        self._blink_on    = True
        self._mat_dirty   = False

    def _update_matrix(self):
        if self._mat_dirty:
            self._init_matrix()
        if self._scroll_len == 0:
            return
        n = min(8, self.mat_chips)
        display_cols = n * 8
        render = True
        if self.mat_mode == 1:
            pass  # static — no animation
        elif self.mat_mode == 2:
            self._blink_tick += 1
            if self._blink_tick >= self.mat_speed:
                self._blink_tick = 0
                self._blink_on = not self._blink_on
            render = self._blink_on
        else:
            self._scroll_tick += 1
            if self._scroll_tick >= self.mat_speed:
                self._scroll_tick = 0
                self._scroll_pos = (self._scroll_pos + 1) % self._scroll_len
        fb = [[0] * n for _ in range(8)]
        if render:
            for col in range(display_cols):
                src      = (self._scroll_pos + col) % self._scroll_len
                col_data = self._scroll_buf[src]
                chip     = col // 8
                bit_pos  = 7 - (col % 8)   # bit7 = leftmost column of chip
                for row in range(8):
                    if col_data & (1 << row):
                        fb[row][chip] |= (1 << bit_pos)
        self._mat_fb = fb

    def update(self, **kwargs):
        for k, v in kwargs.items():
            if hasattr(self, k):
                setattr(self, k, v)
        self._recompute()

    def _recompute(self):
        self._board.oc_limit_mA = self.oc_limit
        self._board.ot_limit_C  = self.ot_limit
        sensors = [FakeINA219(INA_ADDRS[i], True, self.ch_mA[i], 12.0) for i in range(4)]
        self._board.read_sensors(sensors, FakeNTC(self.temp_C))
        self._board.check_safety()

    # ---- WLED state -----------------------------------------

    @property
    def on(self) -> bool:
        return self._board.briT > 0

    @property
    def bri(self) -> int:
        return self._board.briT if self._board.briT > 0 else 128

    def set_bri(self, bri: int, on: bool | None = None):
        if on is False:
            self._board.briT = 0
        elif on is True:
            self._board.briT = max(1, bri)
        else:
            self._board.briT = bri

    def usermod_info(self) -> dict:
        u: dict[str, Any] = {}
        total_A = 0.0
        total_W = 0.0
        for i in range(4):
            mA = self._board.ch_mA[i]
            V  = self._board.ch_V[i] if self._board.ch_ok[i] else 0.0
            A  = mA / 1000.0
            W  = A * V
            total_A += A
            total_W += W
            u[f"CH{i+1} Current"] = [round(A, 3), " A"]
            u[f"CH{i+1} Power"]   = [round(W, 2), " W"]
        u["Total Current"] = [round(total_A, 3), " A"]
        u["Total Power"]   = [round(total_W, 2), " W"]
        t = self._board.temp_C
        u["Board Temp"] = [int(t), " °C"] if not math.isnan(t) else ["N/A"]
        if self._board.safety_tripped:
            u["Safety"] = ["SHUTDOWN ACTIVE"]
        u["Matrix Sign"] = ["<a href='/sign' target='_blank'>Sign Control ↗</a>", ""]
        return u

    def info_json(self) -> dict:
        return {
            "ver": "0.17.0-sim",
            "vid": 2400000,
            "cn": "BFJ-Simulator",
            "release": "Simulation",
            "repo": "",
            "deviceId": "bfj-sim",
            "leds": {
                "count": 64,
                "pwr": int(sum(self._board.ch_mA)),
                "fps": 30,
                "maxpwr": 12000,
                "maxseg": 32,
                "bootps": 0,
                "seglc": [1],
                "lc": 1,
                "rgbw": False,
                "wv": False,
                "cct": False,
            },
            "str": False,
            "name": "BFJ LED Controller (SIM)",
            "udpport": 21324,
            "simplifiedui": False,
            "live": False,
            "liveseg": -1,
            "lm": "",
            "lip": "",
            "ws": len(self._ws_clients),
            "fxcount": len(EFFECTS),
            "palcount": len(PALETTES),
            "wifi": {"bssid": "", "rssi": -60, "signal": 80, "channel": 6},
            "fs": {"u": 0, "t": 4096, "pmt": 0},
            "ndc": -1,
            "arch": "esp32",
            "core": "0.17.0",
            "lwip": 0,
            "freeheap": 200000,
            "uptime": int(time.time() % 86400),
            "time": "",
            "opt": 143,
            "brand": "Buffalo Jump Forge",
            "product": "LED Controller v1.0",
            "mac": "AA:BB:CC:DD:EE:FF",
            "ip": "127.0.0.1",
            "u": self.usermod_info(),
        }

    def _apply_sign_state(self, um: dict):
        """Apply BFJ_PowerMonitor_MatrixControl sign fields from a JSON state dict."""
        if not um:
            return
        changed = False
        if "matrixMsg"   in um: self.mat_msg   = str(um["matrixMsg"])[:64]; changed = True
        if "matrixMode"  in um: self.mat_mode  = int(um["matrixMode"]) % 3; changed = True
        if "matrixSpeed" in um: self.mat_speed = max(1, min(10, int(um["matrixSpeed"]))); changed = True
        if "matrixChips" in um: self.mat_chips = max(1, min(8, int(um["matrixChips"])))
        if changed:
            self._mat_dirty = True

    def state_json(self) -> dict:
        return {
            "on": self.on,
            "bri": self.bri,
            "transition": 7,
            "bs": 0,
            "ps": -1,
            "pl": -1,
            "ledmap": -1,
            "nl": {"on": False, "dur": 60, "mode": 1, "tbri": 0, "rem": -1},
            "udpn": {"send": False, "recv": False, "sgrp": 0, "rgrp": 0},
            "lor": 0,
            "mainseg": 0,
            "seg": [{
                "id": 0, "start": 0, "stop": 64, "len": 64,
                "grp": 1, "spc": 0, "of": 0, "on": True,
                "frz": False, "bri": 255, "cct": 127,
                "col": [[255, 160, 0], [0, 0, 0], [0, 0, 0]],
                "fx": 0, "sx": 128, "ix": 128, "pal": 0,
                "c1": 128, "c2": 128, "c3": 16,
                "sel": True, "rev": False, "mi": False,
                "o1": False, "o2": False, "o3": False,
                "si": 0, "m12": 0, "lc": 1,
            }],
            "BFJ_PowerMonitor_MatrixControl": {
                "matrixMsg":       self.mat_msg,
                "matrixMode":      self.mat_mode,
                "matrixSpeed":     self.mat_speed,
                "matrixIntensity": 8,
                "matrixChips":     self.mat_chips,
            },
        }

    def si_json(self) -> dict:
        return {"state": self.state_json(), "info": self.info_json()}

    async def broadcast(self):
        """Push state+info to all connected WebSocket clients."""
        msg = json.dumps(self.si_json())
        dead = []
        for ws in self._ws_clients:
            try:
                await ws.send_text(msg)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self._ws_clients.remove(ws)


sim = SimState()

# ---- Minimal effects / palettes lists ----------------------------------------

EFFECTS = [
    "Solid", "Blink", "Breathe", "Wipe", "Wipe Random", "Random Colors",
    "Sweep", "Dynamic", "Colorloop", "Rainbow", "Scan", "Scan Dual",
    "Fade", "Theater", "Theater Rainbow", "Running", "Saw", "Twinkle",
    "Dissolve", "Dissolve Rnd", "Sparkle", "Sparkle+", "Strobe",
    "Strobe Rainbow", "Strobe Mega", "Blink Rainbow", "Chase",
    "Chase Random", "Chase Rainbow", "Chase Flash", "Chase Flash Rnd",
    "Rainbow Runner", "Colorful", "Traffic Light", "Sweep Random",
    "Running 2", "Aurora", "Stream", "Scanner", "Lighthouse", "Fireworks",
    "Rain", "Merry Christmas", "Fire Flicker", "Gradient", "Loading",
    "Police", "Police All", "Two Dots", "Two Areas", "Circus",
    "Halloween", "Tri Chase", "Tri Wipe", "Tri Fade", "Lightning",
    "Ice Fire", "Simplicity", "Multi Strobe", "Birthday", "Solid Pattern",
    "Solid Pattern Tri", "Overlap", "Tetrix", "Fire 2012", "Noise 1",
    "Noise 2", "Noise 3", "Noise 4", "Colortwinkles", "Lake", "Meteor",
    "Meteor Smooth", "Railway", "Ripple", "Twinklefox", "Twinklecat",
    "Halloween Eyes", "Solid Color Cycles", "Perlin Move", "Perlin Wave",
]

PALETTES = [
    "Default", "* Random Cycle", "* Color 1", "* Colors 1&2",
    "* Color Gradient", "* Colors Only", "Party", "Cloud", "Lava",
    "Ocean", "Forest", "Rainbow", "Rainbow Bands", "Sunset",
    "Rivendell", "Breeze", "Red & Blue", "Yellowout", "Analogous",
    "Splash", "Pastel", "Sunset 2", "Beech", "Vintage", "Departure",
    "Landscape", "Beach", "Sherbet", "Hult", "Hult 64",
]

def _default_gradient(idx: int) -> list:
    """Simple 2-stop gradient seeded by palette index."""
    r1, g1, b1 = (idx * 37) % 256, (idx * 91) % 256, (idx * 137) % 256
    r2, g2, b2 = (255 - r1), (255 - g1), (128 + b1) % 256
    return [[0, r1, g1, b1], [255, r2, g2, b2]]

PALETTE_COLORS: dict[int, list] = {
    0:  [[0,255,0,0],[42,255,167,0],[85,255,255,0],[128,0,255,0],[170,0,255,255],[212,0,0,255],[255,255,0,0]],
    1:  ["r","r"],
    2:  ["r"],
    3:  ["r","r"],
    4:  ["r","r"],
    5:  ["r","r","r"],
    6:  [[0,148,0,211],[64,75,0,130],[128,0,0,255],[192,255,0,0],[255,255,165,0]],
    7:  [[0,150,200,255],[128,100,150,200],[255,200,220,255]],
    8:  [[0,0,0,0],[128,180,60,0],[255,255,200,0]],
    9:  [[0,0,0,128],[85,0,80,160],[170,0,180,180],[255,0,100,255]],
    10: [[0,0,60,0],[128,0,130,0],[255,0,255,0]],
    11: [[0,255,0,0],[42,255,167,0],[85,255,255,0],[128,0,255,0],[170,0,0,255],[212,255,0,255],[255,255,0,0]],
    12: [[0,255,0,0],[15,255,0,0],[30,0,0,0],[50,0,0,0],[65,0,255,0],[85,0,255,0],[100,0,0,0]],
    13: [[0,120,0,200],[128,255,140,0],[255,255,50,0]],
    14: [[0,0,5,25],[64,15,10,5],[128,80,50,20],[255,200,160,100]],
    15: [[0,200,230,255],[128,100,180,255],[255,50,120,200]],
    16: [[0,255,0,0],[128,0,0,0],[255,0,0,255]],
    17: [[0,255,200,0],[128,255,255,0],[255,200,255,0]],
    18: [[0,255,0,0],[85,255,165,0],[170,255,255,0],[255,0,255,255]],
    19: [[0,0,0,255],[128,0,255,100],[255,255,0,0]],
    20: [[0,255,200,200],[128,200,200,255],[255,200,255,200]],
    21: [[0,120,0,200],[128,255,100,0],[255,200,50,0]],
    22: [[0,165,120,90],[128,120,90,70],[255,200,160,120]],
    23: [[0,100,60,30],[128,150,100,60],[255,80,40,20]],
    24: [[0,0,0,100],[85,0,50,0],[170,50,10,0],[255,100,0,0]],
    25: [[0,0,100,0],[85,0,50,100],[170,80,100,0],[255,150,100,50]],
    26: [[0,0,80,200],[128,180,200,200],[255,255,200,150]],
    27: [[0,255,100,50],[128,255,200,100],[255,200,150,200]],
    28: [[0,100,0,100],[128,200,80,200],[255,100,200,100]],
    29: [[0,50,0,50],[64,100,50,100],[128,50,100,50],[192,100,100,50],[255,50,50,100]],
}

# ---- Lifespan / background task ---------------------------------------------

@asynccontextmanager
async def lifespan(app: FastAPI):
    task = asyncio.create_task(_sim_ticker())
    yield
    task.cancel()

async def _sim_ticker():
    """Advance auto-cycle, recompute board state, push to WS clients every 100ms."""
    while True:
        await asyncio.sleep(_TICK_INTERVAL)
        sim.tick_cycle()
        sim._recompute()
        if sim._ws_clients:
            await sim.broadcast()

# ---- App setup ---------------------------------------------------------------

app = FastAPI(lifespan=lifespan)

# ---- WebSocket ---------------------------------------------------------------

@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    sim._ws_clients.append(ws)
    # Send initial state immediately on connect
    await ws.send_text(json.dumps(sim.si_json()))
    try:
        while True:
            raw = await ws.receive_text()
            try:
                cmd = json.loads(raw)
            except json.JSONDecodeError:
                continue
            # Handle state commands
            if "on" in cmd or "bri" in cmd:
                bri = cmd.get("bri", sim.bri)
                on  = cmd.get("on", None)
                sim.set_bri(bri, on)
            # If v:true or any command, send back state+info
            if cmd.get("v") or "on" in cmd or "bri" in cmd:
                await ws.send_text(json.dumps(sim.si_json()))
    except WebSocketDisconnect:
        if ws in sim._ws_clients:
            sim._ws_clients.remove(ws)

# ---- WLED JSON API -----------------------------------------------------------

@app.get("/json/si")
async def json_si():
    return sim.si_json()

@app.post("/json/si")
async def json_si_post(body: dict = {}):
    if "on" in body or "bri" in body:
        sim.set_bri(body.get("bri", sim.bri), body.get("on"))
    sim._apply_sign_state(body.get("BFJ_PowerMonitor_MatrixControl", {}))
    await sim.broadcast()
    return sim.si_json()

@app.get("/json/state")
async def json_state():
    return sim.state_json()

@app.post("/json/state")
async def json_state_post(body: dict = {}):
    if "on" in body or "bri" in body:
        sim.set_bri(body.get("bri", sim.bri), body.get("on"))
    sim._apply_sign_state(body.get("BFJ_PowerMonitor_MatrixControl", {}))
    await sim.broadcast()
    return sim.state_json()

@app.get("/json/info")
async def json_info():
    return sim.info_json()

@app.get("/json")
async def json_all():
    return {**sim.si_json(), "effects": EFFECTS, "palettes": PALETTES}

@app.post("/json")
async def json_all_post(body: dict = {}):
    if "on" in body or "bri" in body:
        sim.set_bri(body.get("bri", sim.bri), body.get("on"))
    sim._apply_sign_state(body.get("BFJ_PowerMonitor_MatrixControl", {}))
    await sim.broadcast()
    return sim.si_json()

@app.get("/json/effects")
async def json_effects():
    return EFFECTS

@app.get("/json/palettes")
async def json_palettes():
    return PALETTES

@app.get("/json/palx")
async def json_palx(page: int = 0):
    page_size = 8
    max_page = (len(PALETTES) - 1) // page_size
    start = page * page_size
    end   = start + page_size
    page_palettes = PALETTES[start:end]
    p = {}
    for i, _name in enumerate(page_palettes):
        pal_id = start + i
        p[str(pal_id)] = PALETTE_COLORS.get(pal_id, _default_gradient(pal_id))
    return {"p": p, "m": max_page}

@app.get("/json/fxdata")
async def json_fxdata():
    return [""] * len(EFFECTS)

@app.get("/json/nodes")
async def json_nodes():
    return {"nodes": []}

@app.get("/json/cfg")
async def json_cfg():
    return {
        "rev": [1, 0], "vid": 2400000,
        "id": {"mdns": "bfj-sim", "name": "BFJ LED Controller (SIM)", "inv": False,
                "vid": "0.17.0"},
        "nw": {"ins": [{"ssid": "", "pskl": 0, "ip": [0,0,0,0], "gw": [0,0,0,0],
                        "sn": [255,255,255,0], "dns": [8,8,8,8]}]},
        "ap": {"ssid": "WLED-AP", "pskl": 8, "chan": 1, "hide": 0, "behav": 0,
               "ip": [4,3,2,1]},
        "wifi": {"sleep": True, "phy": 1},
        "hw": {"led": {"total": 64, "maxpwr": 850, "ledma": 55, "cct": False,
                       "cr": False, "cb": 0, "fps": 42, "rgbwm": 255,
                       "ins": [{"start": 0, "len": 64, "pin": [16], "order": 0,
                                "rev": False, "skip": 0, "type": 22,
                                "ref": False, "rgbwm": 255, "freq": 0}]}},
        "if": {"i2c-pin": [21, 22], "spi-pin": [32, 33, 27]},
        "light": {"scale-bri": 100, "pal-mode": 0, "aseg": False},
        "def": {"ps": 1, "on": True, "bri": 128},
        "interfaces": {},
        "ol": {"clock": 0},
        "timers": {},
        "ota": {"lock": False, "lock-wifi": False, "aota": False},
        "um": {"BFJ_PowerMonitor_MatrixControl": {
            "enabled": True, "interval": 500,
            "oc_mA": sim.oc_limit, "ot_C": sim.ot_limit,
            "matrixEnabled": True, "matrixChips": 4, "matrixIntensity": 8,
        }},
    }

@app.get("/win")
async def win(T: int | None = None, A: int | None = None):
    if T is not None:
        sim.set_bri(T, on=T > 0)
    return Response(content="OK", media_type="text/plain")

@app.get("/presets.json")
async def presets():
    return {}

@app.get("/holidays.json")
async def holidays():
    return {}

@app.get("/version-info.json")
async def version_info():
    return {"version": "0.17.0-sim", "build": 2400000}

# ---- Filesystem simulation (version-info.json, presets, etc.) ---------------
# Real WLED uses SPIFFS/LittleFS; we keep an in-memory store.

_fs_store: dict[str, bytes] = {}

@app.post("/upload")
async def upload_file(request: Request):
    from fastapi import Form
    form = await request.form()
    for field_name, field_value in form.items():
        if hasattr(field_value, "filename") and field_value.filename:
            content = await field_value.read()
            _fs_store[field_value.filename] = content
    return Response(content="OK", media_type="text/plain")

@app.get("/edit")
async def edit_get(request: Request):
    path = request.query_params.get("path", "")
    if not path:
        return Response(content="", status_code=400)
    # Strip leading slash for dict key
    key = path.lstrip("/")
    if key in _fs_store:
        return Response(content=_fs_store[key], media_type="application/json")
    return Response(content="File not found", status_code=404)

# ---- Simulator control API --------------------------------------------------

@app.get("/sim/state")
async def sim_state():
    ch_A = [mA / 1000.0 for mA in sim._board.ch_mA]
    ch_V = list(sim._board.ch_V)
    ch_W = [ch_A[i] * ch_V[i] for i in range(4)]
    return {
        "ch_mA":      sim.ch_mA,
        "temp_C":     sim.temp_C,
        "oc_limit":   sim.oc_limit,
        "ot_limit":   sim.ot_limit,
        "auto_cycle": sim.auto_cycle,
        "step_label": sim.cycle_label,
        "step_idx":   sim._step_idx,
        "step_total": len(CYCLE_STEPS),
        "board": {
            "ch_mA":    list(sim._board.ch_mA),
            "ch_A":     [round(a, 4) for a in ch_A],
            "ch_V":     [round(v, 3) for v in ch_V],
            "ch_W":     [round(w, 3) for w in ch_W],
            "total_A":  round(sum(ch_A), 4),
            "total_W":  round(sum(ch_W), 3),
            "temp_C":   sim._board.temp_C,
            "safety":   sim._board.safety_tripped,
            "briT":     sim._board.briT,
        },
        "matrix": {
            "fb":    sim._mat_fb,
            "chips": sim.mat_chips,
            "msg":   sim.mat_msg,
            "mode":  sim.mat_mode,
            "speed": sim.mat_speed,
        },
    }

@app.post("/sim/auto")
async def sim_auto_toggle(body: dict):
    sim.auto_cycle = bool(body.get("enabled", not sim.auto_cycle))
    return {"auto_cycle": sim.auto_cycle}

@app.post("/sim/matrix")
async def sim_matrix_config(body: dict):
    if "msg"   in body: sim.mat_msg   = str(body["msg"])[:64]
    if "mode"  in body: sim.mat_mode  = int(body["mode"]) % 3
    if "speed" in body: sim.mat_speed = max(1, min(10, int(body["speed"])))
    if "chips" in body: sim.mat_chips = max(1, min(8, int(body["chips"])))
    sim._mat_dirty = True
    return {"ok": True}

@app.post("/sim/update")
async def sim_update(body: dict):
    if "ch_mA" in body:
        vals = body["ch_mA"]
        if isinstance(vals, list) and len(vals) == 4:
            sim.ch_mA = [float(v) for v in vals]
    if "temp_C"   in body: sim.temp_C   = float(body["temp_C"])
    if "oc_limit" in body: sim.oc_limit = float(body["oc_limit"])
    if "ot_limit" in body: sim.ot_limit = float(body["ot_limit"])
    sim._recompute()
    await sim.broadcast()
    return await sim_state()

# ---- Simulator control page --------------------------------------------------

SIM_HTML = """<!doctype html>
<html>
<head>
<meta charset="utf-8">
<title>BFJ PowerMonitor — Sensor Simulator</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: monospace; background: #111; color: #ccc;
         padding: 20px; max-width: 560px; }
  h1 { color: #7af; font-size: 1.1em; margin-bottom: 16px; }
  h2 { color: #aaa; font-size: 0.85em; text-transform: uppercase;
       letter-spacing: 2px; margin: 16px 0 8px; }
  .row { display: flex; align-items: center; gap: 10px; margin: 8px 0; }
  label { width: 160px; font-size: 0.85em; color: #999; flex-shrink: 0; }
  input[type=range] { flex: 1; accent-color: #7af; }
  .val { width: 60px; text-align: right; font-size: 0.9em; color: #fff; }
  .auto-box { background: #0d1a2a; border: 1px solid #2a4a6a; border-radius: 4px;
              padding: 10px 12px; margin-bottom: 12px; }
  .auto-row { display: flex; align-items: center; gap: 12px; }
  .step-label { font-size: 0.9em; color: #7af; font-weight: bold; flex: 1; }
  .step-prog  { font-size: 0.75em; color: #555; }
  .btn-auto { padding: 4px 12px; border-radius: 3px; border: 1px solid #7af;
              background: #1a3a5a; color: #7af; cursor: pointer; font-size: 0.8em; }
  .btn-auto.off { border-color: #555; background: #1a1a1a; color: #555; }
  .status-box { background: #1a1a1a; border: 1px solid #333; border-radius: 4px;
                padding: 12px; margin-top: 16px; font-size: 0.85em; }
  .status-box table { width: 100%; border-collapse: collapse; }
  .status-box td { padding: 2px 4px; }
  .status-box td.lbl  { color: #666; width: 5em; }
  .status-box td.val  { text-align: right; color: #fff; width: 5.5em; }
  .status-box td.val2 { text-align: right; color: #888; width: 5.5em; }
  .status-box tr.sep td { border-top: 1px solid #2a2a2a; padding-top: 5px; }
  .ok    { color: #4c4; }
  .warn  { color: #fa4; }
  .fault { color: #f44; font-weight: bold; }
  .note  { color: #555; font-size: 0.75em; margin-top: 12px; }
  a { color: #7af; }
  .matrix-wrap { margin: 16px 0 4px;
                 background: #0a0a0a; border: 1px solid #222; border-radius: 4px;
                 padding: 8px; display: inline-block; }
  #mat-canvas  { display: block; }
  .mat-ctrl    { display: flex; align-items: center; gap: 8px; margin: 6px 0; }
  .mat-ctrl label { width: 60px; font-size: 0.8em; color: #888; flex-shrink: 0; }
  .mat-ctrl input[type=text]   { flex: 1; background: #1a1a1a; color: #fff;
                                  border: 1px solid #333; padding: 4px 6px;
                                  font-family: monospace; font-size: 0.9em; border-radius: 3px; }
  .mat-ctrl select { flex: 1; background: #1a1a1a; color: #ccc;
                     border: 1px solid #333; padding: 4px; border-radius: 3px; }
  .mat-ctrl input[type=range] { flex: 1; accent-color: #fa0; }
  .btn-apply { padding: 4px 10px; border-radius: 3px; border: 1px solid #fa0;
               background: #1a1200; color: #fa0; cursor: pointer; font-size: 0.8em; }
</style>
</head>
<body>
<h1>BFJ PowerMonitor — Sensor Simulator</h1>
<p class="note" style="margin-bottom:12px">
  Open <a href="/" target="_blank">localhost:5000</a> for the WLED UI  ·
  <a href="/sign" target="_blank">Sign control</a>
</p>

<div class="auto-box">
  <div class="auto-row">
    <span class="step-label" id="step-label">—</span>
    <span class="step-prog" id="step-prog"></span>
    <button class="btn-auto" id="btn-auto" onclick="toggleAuto()">Auto</button>
  </div>
</div>

<h2>Matrix Display</h2>
<div class="matrix-wrap">
  <canvas id="mat-canvas"></canvas>
</div>
<div class="mat-ctrl">
  <label>Message</label>
  <input type="text" id="mat-msg" value="HELLO" maxlength="64">
  <button class="btn-apply" onclick="applyMatrix()">Apply</button>
</div>
<div class="mat-ctrl">
  <label>Mode</label>
  <select id="mat-mode">
    <option value="0">Scroll</option>
    <option value="1">Static</option>
    <option value="2">Blink</option>
  </select>
</div>
<div class="row">
  <label>Speed</label>
  <input type="range" id="mat-speed" min="1" max="10" step="1" value="3"
         oninput="document.getElementById('v-mat-speed').textContent=this.value">
  <span class="val" id="v-mat-speed">3</span>
</div>

<h2>Channel Currents</h2>
<div class="row"><label>CH1 Current</label>
  <input type="range" id="ch1" min="0" max="4000" step="10" value="100">
  <span class="val" id="v-ch1">100</span> mA
</div>
<div class="row"><label>CH2 Current</label>
  <input type="range" id="ch2" min="0" max="4000" step="10" value="100">
  <span class="val" id="v-ch2">100</span> mA
</div>
<div class="row"><label>CH3 Current</label>
  <input type="range" id="ch3" min="0" max="4000" step="10" value="100">
  <span class="val" id="v-ch3">100</span> mA
</div>
<div class="row"><label>CH4 Current</label>
  <input type="range" id="ch4" min="0" max="4000" step="10" value="100">
  <span class="val" id="v-ch4">100</span> mA
</div>

<h2>Temperature</h2>
<div class="row"><label>Board Temp</label>
  <input type="range" id="temp" min="-10" max="100" step="0.5" value="25">
  <span class="val" id="v-temp">25.0</span> °C
</div>

<h2>Safety Limits</h2>
<div class="row"><label>OC limit (mA)</label>
  <input type="range" id="oc_limit" min="500" max="5000" step="100" value="3000">
  <span class="val" id="v-oc_limit">3000</span> mA
</div>
<div class="row"><label>OT limit (°C)</label>
  <input type="range" id="ot_limit" min="40" max="100" step="1" value="70">
  <span class="val" id="v-ot_limit">70</span> °C
</div>

<div class="status-box">
  <table>
    <thead>
      <tr>
        <td class="lbl"></td>
        <td class="val" style="color:#555;font-size:0.85em">Current</td>
        <td class="val2" style="color:#555;font-size:0.85em">Voltage</td>
        <td class="val2" style="color:#555;font-size:0.85em">Power</td>
      </tr>
    </thead>
    <tbody>
      <tr><td class="lbl">CH1</td><td class="val" id="s-ch1-A">—</td><td class="val2" id="s-ch1-V">—</td><td class="val2" id="s-ch1-W">—</td></tr>
      <tr><td class="lbl">CH2</td><td class="val" id="s-ch2-A">—</td><td class="val2" id="s-ch2-V">—</td><td class="val2" id="s-ch2-W">—</td></tr>
      <tr><td class="lbl">CH3</td><td class="val" id="s-ch3-A">—</td><td class="val2" id="s-ch3-V">—</td><td class="val2" id="s-ch3-W">—</td></tr>
      <tr><td class="lbl">CH4</td><td class="val" id="s-ch4-A">—</td><td class="val2" id="s-ch4-V">—</td><td class="val2" id="s-ch4-W">—</td></tr>
      <tr class="sep">
        <td class="lbl" style="color:#aaa">Total</td>
        <td class="val" id="s-total-A">—</td>
        <td class="val2"></td>
        <td class="val2" id="s-total-W">—</td>
      </tr>
      <tr class="sep"><td class="lbl">Temp</td><td class="val" colspan="3" id="s-temp">—</td></tr>
      <tr><td class="lbl">Safety</td><td class="val" colspan="3" id="s-safety">—</td></tr>
      <tr><td class="lbl">briT</td><td class="val" colspan="3" id="s-bri">—</td></tr>
    </tbody>
  </table>
</div>

<script>
const fields = ["ch1","ch2","ch3","ch4","temp","oc_limit","ot_limit"];
let dirty = false;
let autoActive = true;

// ---- Matrix dot-grid renderer ------------------------------------------------
function drawMatrix(fb, chips) {
    const canvas = document.getElementById("mat-canvas");
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    const DOT = 9, GAP = 2, CELL = DOT + GAP;
    const SEP = 5;   // extra gap between chip modules
    const PAD = 4;
    const cols = chips * 8, rows = 8;
    canvas.width  = cols * CELL + (chips - 1) * SEP + PAD * 2;
    canvas.height = rows * CELL + PAD * 2;
    ctx.fillStyle = "#080808";
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    for (let row = 0; row < rows; row++) {
        const rowBytes = (row < fb.length) ? fb[row] : [];
        for (let chip = 0; chip < chips; chip++) {
            const byte = (chip < rowBytes.length) ? rowBytes[chip] : 0;
            for (let bit = 0; bit < 8; bit++) {
                const col = chip * 8 + bit;
                const lit  = (byte >> (7 - bit)) & 1;   // bit7 = leftmost col
                const x = PAD + col * CELL + chip * SEP;
                const y = PAD + row * CELL;
                ctx.fillStyle = lit ? "#FFA020" : "#1a1a1a";
                ctx.fillRect(x, y, DOT, DOT);
            }
        }
    }
    // Subtle chip-boundary lines
    ctx.fillStyle = "#080808";
    for (let c = 1; c < chips; c++) {
        const x = PAD + c * 8 * CELL + c * SEP - SEP;
        ctx.fillRect(x, 0, SEP, canvas.height);
    }
}

async function applyMatrix() {
    await fetch("/sim/matrix", {
        method: "POST",
        headers: {"Content-Type": "application/json"},
        body: JSON.stringify({
            msg:   document.getElementById("mat-msg").value,
            mode:  parseInt(document.getElementById("mat-mode").value),
            speed: parseInt(document.getElementById("mat-speed").value),
        })
    });
}

fields.forEach(id => {
  const el = document.getElementById(id);
  el.addEventListener("input", () => {
    const isInt = ["ch1","ch2","ch3","ch4","oc_limit","ot_limit"].includes(id);
    document.getElementById("v-"+id).textContent =
      isInt ? Math.round(el.value) : parseFloat(el.value).toFixed(1);
    dirty = true;
  });
});

async function toggleAuto() {
  const r = await fetch("/sim/auto", {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify({enabled: !autoActive})
  });
  const d = await r.json();
  autoActive = d.auto_cycle;
  updateAutoBtn();
}

function updateAutoBtn() {
  const btn = document.getElementById("btn-auto");
  btn.textContent = autoActive ? "Auto  ON" : "Auto OFF";
  btn.className = autoActive ? "btn-auto" : "btn-auto off";
}

async function push() {
  if (!dirty || autoActive) return;
  dirty = false;
  const ch_mA = ["ch1","ch2","ch3","ch4"].map(id =>
    parseFloat(document.getElementById(id).value));
  const body = {
    ch_mA,
    temp_C:   parseFloat(document.getElementById("temp").value),
    oc_limit: parseFloat(document.getElementById("oc_limit").value),
    ot_limit: parseFloat(document.getElementById("ot_limit").value),
  };
  await fetch("/sim/update", {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify(body)
  });
}

async function poll() {
  const r = await fetch("/sim/state");
  const d = await r.json();
  const b = d.board;
  const oc = d.oc_limit;

  // Sync sliders to auto-cycle values when auto is on
  if (d.auto_cycle) {
    ["ch1","ch2","ch3","ch4"].forEach((id, i) => {
      document.getElementById(id).value = d.ch_mA[i];
      document.getElementById("v-"+id).textContent = Math.round(d.ch_mA[i]);
    });
    document.getElementById("temp").value = d.temp_C;
    document.getElementById("v-temp").textContent = parseFloat(d.temp_C).toFixed(1);
  }
  autoActive = d.auto_cycle;
  updateAutoBtn();

  // Scenario label
  document.getElementById("step-label").textContent =
    d.auto_cycle ? d.step_label : "Manual";
  document.getElementById("step-prog").textContent =
    d.auto_cycle ? `step ${d.step_idx + 1}/${d.step_total}` : "";

  ["ch1","ch2","ch3","ch4"].forEach((id, i) => {
    const cls = b.ch_mA[i] > oc ? "val fault" :
                b.ch_mA[i] > oc * 0.9 ? "val warn" : "val ok";
    const eA = document.getElementById("s-"+id+"-A");
    const eV = document.getElementById("s-"+id+"-V");
    const eW = document.getElementById("s-"+id+"-W");
    eA.textContent = b.ch_A[i].toFixed(3) + " A";
    eA.className   = cls;
    eV.textContent = b.ch_V[i].toFixed(2) + " V";
    eW.textContent = b.ch_W[i].toFixed(2) + " W";
  });

  const tAEl = document.getElementById("s-total-A");
  const tWEl = document.getElementById("s-total-W");
  tAEl.textContent = b.total_A.toFixed(3) + " A";
  tAEl.className   = "val";
  tWEl.textContent = b.total_W.toFixed(2) + " W";

  const t = b.temp_C;
  const tEl = document.getElementById("s-temp");
  const ot = d.ot_limit;
  tEl.textContent = isNaN(t) ? "N/A" : t.toFixed(1) + " °C";
  tEl.className = "val " + (t > ot ? "fault" : t > ot - 5 ? "warn" : "ok");

  const sEl = document.getElementById("s-safety");
  sEl.textContent = b.safety ? "SHUTDOWN ACTIVE" : "OK";
  sEl.className   = "val " + (b.safety ? "fault" : "ok");

  const bEl = document.getElementById("s-bri");
  bEl.textContent = b.briT === 0 ? "0 (OFF)" : b.briT + " (ON)";
  bEl.className   = "val " + (b.briT === 0 ? "fault" : "ok");

  if (d.matrix) {
    drawMatrix(d.matrix.fb, d.matrix.chips);
    // Sync controls only when not focused (don't interrupt typing)
    const msgEl = document.getElementById("mat-msg");
    if (document.activeElement !== msgEl)
        msgEl.value = d.matrix.msg;
    document.getElementById("mat-mode").value  = d.matrix.mode;
    document.getElementById("mat-speed").value = d.matrix.speed;
    document.getElementById("v-mat-speed").textContent = d.matrix.speed;
  }
}

setInterval(push, 100);
setInterval(poll, 100);
poll();
</script>
</body>
</html>
"""

@app.get("/sim", response_class=HTMLResponse)
async def sim_page():
    return SIM_HTML

# ---- Sign control page -------------------------------------------------------

@app.get("/sign")
async def sign_page():
    target = USERMOD_DIR / "sign.htm"
    if target.exists():
        return FileResponse(target, media_type="text/html")
    return Response(content="sign.htm not found", status_code=404)

# ---- Settings URL mapping ---------------------------------------------------
# WLED navigation links to /settings/wifi, /settings/leds, etc.
# Map these to the matching .htm files in the data dir.

SETTINGS_MAP: dict[str, str] = {
    "":         "settings.htm",
    "wifi":     "settings_wifi.htm",
    "leds":     "settings_leds.htm",
    "ui":       "settings_ui.htm",
    "sync":     "settings_sync.htm",
    "time":     "settings_time.htm",
    "sec":      "settings_sec.htm",
    "um":       "settings_um.htm",
    "2D":       "settings_2D.htm",
    "dmx":      "settings_dmx.htm",
    "pins":     "settings_pin.htm",
    "pininfo":  "settings_pininfo.htm",
}

# LED types for ESP32 (must match what WLED firmware exposes)
LED_TYPES = [
    {"i": 22, "c": 1,  "t": "D",  "n": "WS2812"},
    {"i": 30, "c": 1,  "t": "D",  "n": "WS2811"},
    {"i": 82, "c": 3,  "t": "D",  "n": "WS2812_WWA"},
    {"i": 40, "c": 1,  "t": "2P", "n": "APA102"},
    {"i": 44, "c": 1,  "t": "2P", "n": "LPD8806"},
    {"i": 50, "c": 1,  "t": "N",  "n": "DDP RGB"},
    {"i": 41, "c": 2,  "t": "A",  "n": "PWM White"},
    {"i": 43, "c": 1,  "t": "A",  "n": "PWM RGB"},
    {"i": 42, "c": 6,  "t": "AA", "n": "PWM CCT"},
    {"i": 0,  "c": 0,  "t": "",   "n": "Disabled"},
]

import json as _json

def _make_settings_js(page: int) -> str:
    """Generate function GetV(){...} for each settings sub-page."""

    def sf(name: str, val) -> str:
        if isinstance(val, str):
            return f'd.Sf.{name}.value="{val}";'
        return f"d.Sf.{name}.value={val};"

    def cb(name: str, val: int) -> str:
        return f"d.Sf.{name}.checked={val};"

    def si(name: str, val: int) -> str:
        return f"d.Sf.{name}.selectedIndex={val};"

    gpio_info = (
        "d.um_p=[-1,21,22,32,33];"   # -1 filler + I2C SDA/SCL + SPI MOSI/CLK
        "d.rsvd=[6,7,8,9,10,11];"    # ESP32 flash pins
        "d.ro_gpio=[34,35,36,39];"   # input-only pins
        "d.max_gpio=40;"
    )

    body = ""

    if page == 0:  # menu: just hide 2D button (we don't have 2D)
        body = ""

    elif page == 1:  # WiFi
        body = (
            "resetWiFi(1);"
            'addWiFi("","","",0,0,0);'
            + sf("CM", "bfj-sim")
            + si("AB", 0)
            + sf("AS", "WLED-SIM")
            + cb("AH", 0)
            + sf("AP", "")
            + sf("AC", 1)
            + sf("TX", 20)
            + cb("FG", 0)
            + cb("WS", 1)
            + 'd.getElementsByClassName("sip")[0].innerHTML="127.0.0.1";'
            + 'd.getElementsByClassName("sip")[1].innerHTML="Not active";'
        )

    elif page == 2:  # LEDs
        led_types_js = _json.dumps(LED_TYPES)
        body = (
            gpio_info
            + f"d.ledTypes={led_types_js};"
            # bLimits(chipID, maxPB, maxM, maxL, maxCO, maxD, maxRMT, maxI2S, maxA, maxBT)
            "bLimits(4,2048,32768,16384,10,16,8,8,16,32);"
            "addLEDs(1);"
            + sf("L00", 16)    # pin 16
            + sf("LC0", 64)    # 64 LEDs
            + sf("LT0", 22)    # WS2812
            + sf("LD0", 0)     # RMT driver
            + sf("CO0", 0)     # RGB order
            + sf("LS0", 0)     # start LED
            + cb("CV0", 0)     # not reversed
            + sf("SL0", 0)     # no skip
            + cb("RF0", 0)     # no off refresh
            + sf("AW0", 0)     # auto white off
            + sf("WO0", 0)     # no swap
            + sf("SP0", 2)     # normal speed
            + sf("LA0", 55)    # 55mA per LED
            + sf("MA0", 0)
            + "resetCOM(10);"
            + sf("CA", 128)    # global brightness
            + cb("BO", 1)      # boot on
            + sf("BP", 0)      # boot preset
            + cb("GB", 0)
            + cb("GC", 1)      # gamma correct
            + sf("GV", "2.8")
            + sf("TD", 7)      # transition delay
            + sf("TP", 0)
            + cb("TH", 0)
            + sf("BF", 100)
            + sf("TB", 0)
            + sf("TL", 1)
            + sf("TW", 0)
            + si("PB", 0)
            + sf("RL", -1)
            + cb("RM", 0)
            + cb("RO", 0)
            + "addBtn(0,-1,0);"
            + cb("IP", 0)
            + sf("TT", 22)
            + sf("IR", -1)
            + sf("IT", 0)
            + cb("MSO", 0)
            + cb("MS", 0)
            + cb("CCT", 0)
            + cb("IC", 0)
            + cb("CR", 0)
            + sf("CB", 0)
            + sf("FR", 42)
            + si("AW", 0)
            + sf("MA", 850)
            + cb("ABL", 1)
            + cb("PPL", 0)
        )

    elif page == 3:  # UI
        body = (
            sf("DS", "BFJ LED Controller (SIM)")
            + cb("SU", 0)
        )

    elif page == 4:  # Sync
        body = gpio_info + sf("EP", 21324) + sf("MG", 239) + sf("MS", 1)

    elif page == 5:  # Time
        body = sf("CF", 0) + sf("TZ", 0) + sf("UO", 0)

    elif page == 6:  # Security
        body = (
            cb("NO", 0)
            + cb("OW", 0)
            + cb("AO", 0)
        )

    elif page == 7:  # DMX
        body = sf("DX", 1) + sf("DM", 1)

    elif page == 8:  # Usermods
        body = (
            gpio_info
            + sf("SDA", 21)
            + sf("SCL", 22)
            + sf("MOSI", 32)
            + sf("SCLK", 33)
            + sf("MISO", -1)
        )

    elif page == 10:  # 2D
        body = sf("SOMP", 0) + sf("PW", 8) + sf("PH", 8)

    return f"function GetV(){{var d=document;{body}}}"


@app.get("/settings/s.js")
async def settings_sjs(p: int = 0):
    js = _make_settings_js(p)
    return Response(content=js, media_type="application/javascript")


@app.get("/settings/{subpage:path}")
async def settings_page(subpage: str):
    filename = SETTINGS_MAP.get(subpage)
    if filename:
        target = DATA_DIR / filename
        if target.exists():
            return FileResponse(target)
    # Fall through: serve relative assets (common.js, style.css, etc.) from data dir
    target = DATA_DIR / subpage
    if target.exists() and target.is_file():
        return FileResponse(target)
    return Response(content="Not found", status_code=404)


@app.post("/settings/{subpage:path}")
async def settings_save(subpage: str):
    from fastapi.responses import RedirectResponse
    return RedirectResponse(url=f"/settings/{subpage}", status_code=303)


@app.get("/settings")
async def settings_root():
    target = DATA_DIR / "settings.htm"
    if target.exists():
        return FileResponse(target)
    return Response(content="Not found", status_code=404)


@app.post("/settings")
async def settings_root_save():
    from fastapi.responses import RedirectResponse
    return RedirectResponse(url="/settings", status_code=303)


# ---- Static files (must be last — catches everything else) ------------------

@app.get("/skin.css")
async def skin_css():
    return Response(content="", media_type="text/css")

@app.get("/{path:path}")
async def static_files(path: str):
    if not path:
        path = "index.htm"
    target = DATA_DIR / path
    if target.exists() and target.is_file():
        return FileResponse(target)
    # Fall back to index.htm for SPA navigation
    index = DATA_DIR / "index.htm"
    if index.exists():
        return FileResponse(index)
    return Response(content="Not found", status_code=404)

# ---- Entry point -------------------------------------------------------------

if __name__ == "__main__":
    print()
    print("  BFJ PowerMonitor — WLED Simulator")
    print()
    print("  WLED UI:    http://localhost:5000")
    print("  Sensor sim: http://localhost:5000/sim")
    print()
    print("  Open both side-by-side. Move sliders on /sim and watch the")
    print("  WLED Info panel update live. Safety trips show in both.")
    print()
    uvicorn.run(app, host="0.0.0.0", port=5000, log_level="warning")
