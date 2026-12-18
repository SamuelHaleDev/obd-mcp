"""A simulated ELM327 adapter plugged into a simulated car.

The simulator speaks the ELM327 text protocol at the byte level (AT commands,
hex OBD requests, ``>`` prompt), so the real python-OBD stack runs against it
unmodified. The car answers like a single-ECU ISO 15765-4 CAN 11-bit/500k
vehicle, which is what a 2005-2007 Ford Escape presents to a generic scan tool.

Nothing here is measured from a real vehicle: every value is invented so the
server and its tests can run with no car attached.
"""

from __future__ import annotations

import math
import time

# Obviously fake VIN (Ford WMI, model-year digit 7 = 2007, serial SIM000).
SIM_VIN = "1FMYU93107KSIM000"
SIM_CALIBRATION_ID = "SIMCAL-ESCAPE-01"

ECU_ID = "7E8"  # engine controller response ID on 11-bit CAN

SCENARIOS = ("healthy", "lean")


def _dtc_bytes(code: str) -> bytes:
    """Encode a DTC such as ``P0171`` into its 2-byte OBD form."""
    system = "PCBU".index(code[0])
    first = (system << 6) | (int(code[1]) << 4) | int(code[2], 16)
    return bytes([first, int(code[3:5], 16)])


def _pct(value: float) -> int:
    return max(0, min(255, round(value * 255 / 100)))


def _trim(value: float) -> int:
    return max(0, min(255, round(value * 128 / 100 + 128)))


def _u16(value: float) -> bytes:
    return max(0, min(0xFFFF, round(value))).to_bytes(2, "big")


def _bitmap(base: int, pids: set[int]) -> bytes:
    """4-byte 'supported PIDs' bitmap for PIDs base+1 .. base+32."""
    bits = 0
    for pid in pids:
        if base < pid <= base + 32:
            bits |= 1 << (32 - (pid - base))
    return bits.to_bytes(4, "big")


class SimVehicle:
    """Engine ECU state for one scenario."""

    # Monitor bit positions in bytes C/D of PID 01 (spark ignition).
    _MON_SUPPORTED = 0b0110_0101  # catalyst, evap, O2 sensor, O2 heater

    def __init__(self, scenario: str = "healthy") -> None:
        if scenario not in SCENARIOS:
            raise ValueError(f"unknown simulator scenario {scenario!r}; choose from {SCENARIOS}")
        self.scenario = scenario
        self.started = time.monotonic()
        self.cleared_at: float | None = None
        lean = scenario == "lean"
        self.stored = ["P0171", "P0174"] if lean else []
        self.pending = ["P0171", "P0174", "P0300"] if lean else []
        # Permanent codes survive a mode 04 clear by design.
        self.permanent = ["P0171"] if lean else []
        self.monitors_incomplete = 0  # all monitors complete at start
        self.base_incomplete = 0
        self.dist_since_clear = 4127  # km
        self.warmups_since_clear = 96
        self.dist_with_mil = 212 if lean else 0
        self.freeze_frame: dict[int, bytes] | None = None
        if lean:
            self.freeze_frame = {
                0x02: _dtc_bytes("P0171"),
                0x03: bytes([0x02, 0x00]),
                0x04: bytes([_pct(41.2)]),
                0x05: bytes([88 + 40]),
                0x06: bytes([_trim(11.7)]),
                0x07: bytes([_trim(24.2)]),
                0x08: bytes([_trim(10.2)]),
                0x09: bytes([_trim(23.4)]),
                0x0C: _u16(2140 * 4),
                0x0D: bytes([72]),
                0x0F: bytes([31 + 40]),
                0x10: _u16(18.4 * 100),
                0x11: bytes([_pct(22.0)]),
            }

    # ----------------------------------------------------------- live data

    def _t(self) -> float:
        return time.monotonic() - self.started

    def _wave(self, period: float, phase: float = 0.0) -> float:
        return math.sin(2 * math.pi * (self._t() / period) + phase)

    def mode01(self) -> dict[int, bytes]:
        lean = self.scenario == "lean"
        mil = bool(self.stored)
        rpm = 740 + 18 * self._wave(3.1) + 9 * self._wave(0.7, 1.0)
        stft1 = (7.0 if lean else 0.8) + 2.4 * self._wave(2.3)
        stft2 = (6.3 if lean else -0.8) + 2.4 * self._wave(2.9, 0.5)
        ltft1 = 19.5 if lean else 2.3
        ltft2 = 18.0 if lean else 1.6
        upstream1 = 0.45 + 0.36 * self._wave(1.3)
        upstream2 = 0.45 + 0.36 * self._wave(1.5, 1.1)
        if lean:  # upstream sensors spend most of their time lean
            upstream1 = max(0.05, upstream1 - 0.22)
            upstream2 = max(0.05, upstream2 - 0.20)
        runtime = int(self._t()) + 600
        status = bytes(
            [
                (0x80 if mil else 0) | len(self.stored),
                0x07 | (self.base_incomplete << 4),
                self._MON_SUPPORTED,
                self.monitors_incomplete,
            ]
        )
        values = {
            0x01: status,
            0x03: bytes([0x02, 0x00]),  # closed loop
            0x04: bytes([_pct(21.5 + 1.5 * self._wave(4.0))]),
            0x05: bytes([91 + 40]),
            0x06: bytes([_trim(stft1)]),
            0x07: bytes([_trim(ltft1)]),
            0x08: bytes([_trim(stft2)]),
            0x09: bytes([_trim(ltft2)]),
            0x0C: _u16(rpm * 4),
            0x0D: bytes([0]),
            0x0E: bytes([round((14.5 + 2 * self._wave(1.9) + 64) * 2)]),
            0x0F: bytes([33 + 40]),
            0x10: _u16((4.1 + 0.2 * self._wave(3.1)) * 100),
            0x11: bytes([_pct(15.3)]),
            0x13: bytes([0x33]),  # B1S1 B1S2 B2S1 B2S2
            0x14: bytes([round(upstream1 * 200), _trim(stft1)]),
            0x15: bytes([round((0.68 + 0.03 * self._wave(9.0)) * 200), 0xFF]),
            0x18: bytes([round(upstream2 * 200), _trim(stft2)]),
            0x19: bytes([round((0.66 + 0.03 * self._wave(11.0)) * 200), 0xFF]),
            0x1C: bytes([0x01]),  # OBD-II as defined by CARB
            0x1F: _u16(runtime),
            0x21: _u16(self.dist_with_mil),
            0x2F: bytes([_pct(62.0)]),
            0x30: bytes([min(255, self.warmups_since_clear)]),
            0x31: _u16(self.dist_since_clear),
            0x33: bytes([99]),
            0x41: bytes([0x00, 0x07 | (self.base_incomplete << 4), self._MON_SUPPORTED, self.monitors_incomplete]),
            0x42: _u16((14.1 + 0.05 * self._wave(5.0)) * 1000),
            0x43: _u16(19.0 * 255 / 100),
            0x45: bytes([_pct(3.5)]),
        }
        supported = set(values)
        values[0x00] = _bitmap(0x00, supported | {0x20})
        values[0x20] = _bitmap(0x20, supported | {0x40})
        values[0x40] = _bitmap(0x40, supported)
        return values

    def battery_voltage(self) -> float:
        return round(14.1 + 0.05 * self._wave(5.0), 1)

    # ------------------------------------------------------------ requests

    def request(self, data: bytes) -> bytes | None:
        """Answer one OBD request payload, or None for no response."""
        if not data:
            return None
        mode, args = data[0], data[1:]
        if mode == 0x01 and len(args) == 1:
            value = self.mode01().get(args[0])
            return None if value is None else bytes([0x41, args[0]]) + value
        if mode == 0x02 and len(args) == 2:
            pid, frame = args
            if frame != 0:
                return None
            if pid == 0x00:
                pids = set(self.freeze_frame or {}) | {0x02}
                return bytes([0x42, 0x00, 0x00]) + _bitmap(0x00, pids)
            if pid == 0x02 and self.freeze_frame is None:
                return bytes([0x42, 0x02, 0x00, 0x00, 0x00])  # no frame stored
            value = (self.freeze_frame or {}).get(pid)
            return None if value is None else bytes([0x42, pid, 0x00]) + value
        if mode == 0x03 and not args:
            return self._dtc_response(0x43, self.stored)
        if mode == 0x07 and not args:
            return self._dtc_response(0x47, self.pending)
        if mode == 0x0A and not args:
            return self._dtc_response(0x4A, self.permanent)
        if mode == 0x04 and not args:
            self.clear()
            return bytes([0x44])
        if mode == 0x09 and len(args) == 1:
            if args[0] == 0x00:
                return bytes([0x49, 0x00]) + _bitmap(0x00, {0x02, 0x04})
            if args[0] == 0x02:
                return bytes([0x49, 0x02, 0x01]) + SIM_VIN.encode("ascii")
            if args[0] == 0x04:
                return bytes([0x49, 0x04, 0x01]) + SIM_CALIBRATION_ID.encode("ascii")
        return None

    @staticmethod
    def _dtc_response(sid: int, codes: list[str]) -> bytes:
        return bytes([sid, len(codes)]) + b"".join(_dtc_bytes(c) for c in codes)

    def clear(self) -> None:
        """Mode 04: erase codes and freeze frame, reset monitors and counters."""
        self.stored = []
        self.pending = []
        self.freeze_frame = None
        self.monitors_incomplete = self._MON_SUPPORTED
        self.base_incomplete = 0
        self.dist_since_clear = 0
        self.warmups_since_clear = 0
        self.dist_with_mil = 0
        self.cleared_at = time.monotonic()


def isotp_frames(payload: bytes) -> list[bytes]:
    """Split a response payload into ISO 15765-2 CAN frames (8 bytes each)."""
    if len(payload) <= 7:
        return [(bytes([len(payload)]) + payload).ljust(8, b"\x00")]
    frames = [bytes([0x10 | (len(payload) >> 8), len(payload) & 0xFF]) + payload[:6]]
    rest, seq = payload[6:], 1
    while rest:
        frames.append((bytes([0x20 | (seq & 0x0F)]) + rest[:7]).ljust(8, b"\x00"))
        rest, seq = rest[7:], seq + 1
    return frames


class SimElm327:
    """ELM327 command interpreter wired to a SimVehicle."""

    VERSION = "ELM327 v1.5"

    def __init__(self, vehicle: SimVehicle) -> None:
        self.vehicle = vehicle
        self.echo = True
        self.headers = False
        self.spaces = True
        self.protocol = "0"  # 0 = automatic
        self.searched = False
        self.header = "7DF"
        self.last = ""

    def handle(self, raw: str) -> str:
        """Take one command line (no CR) and return the full reply with prompt."""
        cmd = raw.replace(" ", "").upper()
        if not cmd:
            cmd = self.last  # a bare CR repeats the previous command
        prefix = (raw + "\r") if self.echo else ""
        if not cmd or any(ord(c) > 126 or ord(c) < 32 for c in cmd):
            return prefix + "?\r\r>"
        self.last = cmd
        lines = self._at(cmd[2:]) if cmd.startswith("AT") else self._obd(cmd)
        return prefix + "\r".join(lines) + "\r\r>"

    # ------------------------------------------------------------ AT layer

    def _at(self, cmd: str) -> list[str]:
        if cmd == "Z" or cmd == "WS":
            self.__init__(self.vehicle)
            return ["", self.VERSION]
        if cmd == "I":
            return [self.VERSION]
        if cmd == "@1":
            return ["OBDII to RS232 Interpreter (simulated)"]
        if cmd == "RV":
            return [f"{self.vehicle.battery_voltage():.1f}V"]
        if cmd in ("E0", "E1"):
            self.echo = cmd == "E1"
            return ["OK"]
        if cmd in ("H0", "H1"):
            self.headers = cmd == "H1"
            return ["OK"]
        if cmd in ("S0", "S1"):
            self.spaces = cmd == "S1"
            return ["OK"]
        if cmd.startswith(("SP", "TP")) and len(cmd) >= 3:
            self.protocol = cmd[2:].lstrip("A") or "0"
            self.searched = False
            return ["OK"]
        if cmd == "DPN":
            if self.protocol == "0":
                return ["A6" if self.searched else "A0"]
            return [self.protocol]
        if cmd == "DP":
            return ["AUTO, ISO 15765-4 (CAN 11/500)" if self.searched else "AUTO"]
        if cmd.startswith("SH"):
            self.header = cmd[2:]
            return ["OK"]
        if cmd[:1] in "ADLMCFKPST" or cmd.startswith(("LP", "PC", "NL")):
            return ["OK"]  # settings we accept but do not model
        return ["?"]

    # ----------------------------------------------------------- OBD layer

    def _obd(self, cmd: str) -> list[str]:
        try:
            # python-OBD may append one digit: the number of frames to wait for.
            data = bytes.fromhex(cmd if len(cmd) % 2 == 0 else cmd[:-1])
        except ValueError:
            return ["?"]
        if self.protocol not in ("0", "6"):
            return ["UNABLE TO CONNECT"]
        prelude = []
        if self.protocol == "0" and not self.searched:
            prelude = ["SEARCHING..."]
        self.searched = True
        # Functional (7DF) and engine-physical (7E0) requests reach our one ECU.
        if self.header not in ("7DF", "7E0"):
            return prelude + ["NO DATA"]
        payload = self.vehicle.request(data)
        if payload is None:
            return prelude + ["NO DATA"]
        sep = " " if self.spaces else ""
        lines = []
        for frame in isotp_frames(payload):
            parts = ([ECU_ID] if self.headers else []) + [f"{b:02X}" for b in frame]
            lines.append(sep.join(parts))
        return prelude + lines
