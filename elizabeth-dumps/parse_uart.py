#!/usr/bin/env python3
"""
parse_uart.py – Parse Lelit Elizabeth V3 UART protocol logs.

Usage:
    python parse_uart.py [file ...]
    (no args: processes all *_filtered.txt in the same folder)
"""

import sys
import re
from pathlib import Path
from typing import Optional

# ── ADC → Temperature polynomials ─────────────────────────────────────────────

def adc_to_c_lo(x: float) -> float:
    """Low-gain ADC → °C"""
    return -1.99514e-7*x**3 + 7.66659e-5*x**2 + 0.546325171*x - 17.22637553

def adc_to_c_hi(x: float) -> float:
    """High-gain ADC → °C"""
    return 2.80075e-7*x**3 - 0.000371374*x**2 + 0.272450858*x - 4.737333399

# ── "Weird-number" decoder ─────────────────────────────────────────────────────

def decode_weird(b0: int, b1: int, b2: int) -> Optional[int]:
    """Convert 3-byte encoded ADC value to uint16."""
    if b2 == 0x7F:
        return (b1 | 0x80) + (b0 << 8)
    if b2 == 0x00:
        return b1 + (b0 << 8)
    return None

# ── Checksum ───────────────────────────────────────────────────────────────────

def cksum(data: list) -> int:
    return sum(data) % 128

# ── Shift-register bit masks ───────────────────────────────────────────────────

# SR1 = jj byte (raw[2] in 0x80 message)
SR1_LED_TOP = 1 << 0   # CN6_1  top LED
SR1_LED_BOT = 1 << 1   # CN6_3  bottom LED
SR1_LED_MID = 1 << 2   # CN6_5  middle LED
SR1_CB      = 1 << 3   # CN9    coffee-boiler (brew) SSR
SR1_SOL_C   = 1 << 4   # FA8    coffee solenoid
SR1_SOL_I   = 1 << 5   # FA10   inlet solenoid (pre-infusion)

# SR2 = ii byte (raw[1] in 0x80 message)
SR2_MANO    = 1 << 0   # CN5    manometer light
SR2_SB      = 1 << 1   # CN7    service/steam-boiler SSR
SR2_PUMP    = 1 << 4   # FA7    pump
SR2_SOL_W   = 1 << 5   # FA9    water solenoid

# ── 0x80  LCC → Control Board ─────────────────────────────────────────────────
# Format: 80 ii jj bb zz
#   ii = SR2, jj = SR1, bb = buttons, zz = checksum

class Msg80:
    def __init__(self, raw: list):
        self.sr2     = raw[1]   # ii
        self.sr1     = raw[2]   # jj
        self.buttons = raw[3]   # bb

    cb      = property(lambda s: bool(s.sr1 & SR1_CB))
    sb      = property(lambda s: bool(s.sr2 & SR2_SB))
    pump    = property(lambda s: bool(s.sr2 & SR2_PUMP))
    sol_c   = property(lambda s: bool(s.sr1 & SR1_SOL_C))
    sol_w   = property(lambda s: bool(s.sr2 & SR2_SOL_W))
    sol_i   = property(lambda s: bool(s.sr1 & SR1_SOL_I))
    mano    = property(lambda s: bool(s.sr2 & SR2_MANO))
    led_top = property(lambda s: bool(s.sr1 & SR1_LED_TOP))
    led_mid = property(lambda s: bool(s.sr1 & SR1_LED_MID))
    led_bot = property(lambda s: bool(s.sr1 & SR1_LED_BOT))
    btn_m   = property(lambda s: bool(s.buttons & 0x08))   # minus (−)
    btn_p   = property(lambda s: bool(s.buttons & 0x04))   # plus  (+)

    def format(self, ts: str) -> str:
        def o(flag: bool) -> str:
            return "ON " if flag else "-- "

        line = (
            f"[{ts}] →  "
            f"CB:{o(self.cb)} SB:{o(self.sb)} P:{o(self.pump)} "
            f"Sol C:{o(self.sol_c)}W:{o(self.sol_w)}I:{o(self.sol_i)}"
        )
        extras = []
        if self.mano:
            extras.append("Mano")
        leds = "".join(c for c, on in [("T", self.led_top), ("M", self.led_mid), ("B", self.led_bot)] if on)
        if leds:
            extras.append(f"LED:{leds}")
        btns = ("−" if self.btn_m else "") + ("+" if self.btn_p else "")
        if btns:
            extras.append(f"Btn:{btns}")
        if extras:
            line += "  [" + " ".join(extras) + "]"
        return line

# ── 0x81  Control Board → LCC ─────────────────────────────────────────────────
# Format: 81 uu cc cc cc ss ss ss CC CC CC SS SS SS tt tt tt zz
#   uu = status,  cc/CC = CB temp lo/hi,  ss/SS = SB temp lo/hi
#   tt = water level,  zz = checksum

class Msg81:
    def __init__(self, raw: list):
        self.status = raw[1]
        self.cb_lo  = decode_weird(raw[2],  raw[3],  raw[4])
        self.sb_lo  = decode_weird(raw[5],  raw[6],  raw[7])
        self.cb_hi  = decode_weird(raw[8],  raw[9],  raw[10])
        self.sb_hi  = decode_weird(raw[11], raw[12], raw[13])
        self.wl     = decode_weird(raw[14], raw[15], raw[16])

    btn_top    = property(lambda s: bool(s.status & 0x08))  # Top (1)
    btn_mid    = property(lambda s: bool(s.status & 0x10))  # Mid (2)
    btn_bot    = property(lambda s: bool(s.status & 0x20))  # Bot (W)
    tank_empty = property(lambda s: bool(s.status & 0x40))

    @property
    def cb_temp(self) -> Optional[float]:
        # prefer high-gain ADC for better resolution
        if self.cb_hi is not None: return adc_to_c_hi(self.cb_hi)
        if self.cb_lo is not None: return adc_to_c_lo(self.cb_lo)
        return None

    @property
    def sb_temp(self) -> Optional[float]:
        if self.sb_hi is not None: return adc_to_c_hi(self.sb_hi)
        if self.sb_lo is not None: return adc_to_c_lo(self.sb_lo)
        return None

    def format(self, ts: str) -> str:
        cb = f"{self.cb_temp:6.1f}°C" if self.cb_temp is not None else "     ?"
        sb = f"{self.sb_temp:6.1f}°C" if self.sb_temp is not None else "     ?"
        if self.wl is None:
            wl = "   ?"
        else:
            wl = f"{self.wl:4d} ({'FULL' if self.wl < 300 else 'LOW!'})"
        extras = []
        btns = "".join(c for c, on in [("1", self.btn_top), ("2", self.btn_mid), ("W", self.btn_bot)] if on)
        if btns:
            extras.append(f"Btn:{btns}")
        if self.tank_empty:
            extras.append("TANK-EMPTY!")
        extra_str = "  [" + " ".join(extras) + "]" if extras else ""
        return f"[{ts}] ←  CB:{cb}  SB:{sb}  WL:{wl}{extra_str}"

# ── Line parser ────────────────────────────────────────────────────────────────

_RE = re.compile(r'\[(\d{2}:\d{2}:\d{2})\].*<<<\s+((?:[0-9A-Fa-f]{2}\s*)+)')

def parse_line(line: str):
    """Returns (ts, msg).  msg is Msg80 | Msg81 | str (error) | None."""
    m = _RE.search(line)
    if not m:
        return None, None
    ts  = m.group(1)
    raw = [int(x, 16) for x in m.group(2).split()]
    if not raw:
        return ts, None

    if raw[0] == 0x80 and len(raw) == 5:
        if cksum(raw[:4]) != raw[4]:
            return ts, f"BAD_CKSUM 80: {' '.join(f'{b:02X}' for b in raw)}"
        return ts, Msg80(raw)

    if raw[0] == 0x81 and len(raw) == 18:
        if cksum(raw[:17]) != raw[17]:
            return ts, f"BAD_CKSUM 81: {' '.join(f'{b:02X}' for b in raw)}"
        return ts, Msg81(raw)

    return ts, None   # unrecognised / incomplete packet

# ── File processor ─────────────────────────────────────────────────────────────

def process_file(path: Path):
    print(f"\n{'━' * 72}")
    print(f"  {path.name}")
    print(f"{'━' * 72}")
    with path.open() as fh:
        for line in fh:
            ts, msg = parse_line(line.rstrip())
            if ts is None or msg is None:
                continue
            if isinstance(msg, str):
                print(f"  ERR: {msg}")
            elif isinstance(msg, Msg80):
                print(msg.format(ts))
            elif isinstance(msg, Msg81):
                print(msg.format(ts))

# ── Entry point ────────────────────────────────────────────────────────────────

if __name__ == "__main__":
    if len(sys.argv) >= 2:
        files = [Path(p) for p in sys.argv[1:]]
    else:
        folder = Path(__file__).parent
        files = sorted(folder.glob("*_filtered.txt"))
        if not files:
            files = [f for f in sorted(folder.glob("*.txt"))
                     if not f.stem.endswith("_filtered")]

    if not files:
        print("No files found.")
        sys.exit(1)

    for path in files:
        process_file(path)
