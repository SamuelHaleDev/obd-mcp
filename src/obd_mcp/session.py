"""Blocking OBD-II session on top of python-OBD.

One ``ObdSession`` owns at most one adapter connection. Every public method is
synchronous, takes the session lock, and returns plain JSON-serialisable data;
the MCP layer in ``server.py`` runs them in worker threads.
"""

from __future__ import annotations

import os
import re
import threading
import time
from typing import Any

import obd
from obd import OBDCommand, OBDStatus
from obd.codes import DTC as DTC_TABLE
from obd.decoders import dtc as decode_dtc_list
from obd.decoders import pid as decode_pid_bitmap
from obd.decoders import raw_string
from obd.elm327 import ELM327
from obd.protocols import ECU
from serial.tools import list_ports

from . import profiles, sim

sim.register()

WIFI_DEFAULT = "192.168.0.10:35000"

# Baud rates tried, in order, when none is given. python-OBD's own order
# starts with the ELM327 defaults 38400 and 9600; 115200 is put first because
# that is what STN-based USB adapters such as the Vgate vLinker FS ship at.
BAUD_ORDER = [115200, 38400, 9600, 230400, 57600, 19200]
ELM327._TRY_BAUDS = BAUD_ORDER

FTDI_VID = 0x0403

# Sensors read when the caller does not name any: the usual first look.
DEFAULT_SENSORS = [
    "RPM", "SPEED", "COOLANT_TEMP", "INTAKE_TEMP", "ENGINE_LOAD", "THROTTLE_POS",
    "MAF", "INTAKE_PRESSURE", "TIMING_ADVANCE", "FUEL_STATUS",
    "SHORT_FUEL_TRIM_1", "LONG_FUEL_TRIM_1", "SHORT_FUEL_TRIM_2", "LONG_FUEL_TRIM_2",
    "O2_B1S1", "O2_B1S2", "O2_B2S1", "O2_B2S2",
    "FUEL_LEVEL", "CONTROL_MODULE_VOLTAGE", "RUN_TIME",
]  # fmt: skip

# Mode 01 entries that are bookkeeping rather than sensors.
_NOT_SENSORS = {"STATUS", "FREEZE_DTC", "STATUS_DRIVE_CYCLE"}

_UNIT_NAMES = {
    "degree_Celsius": "degC",
    "revolutions_per_minute": "rpm",
    "kilopascal": "kPa",
    "kilometer_per_hour": "km/h",
    "kilometer": "km",
    "percent": "%",
    "gps": "g/s",
    "grams_per_second": "g/s",
    "volt": "V",
    "second": "s",
    "minute": "min",
    "degree": "deg",
    "pascal": "Pa",
    "milliampere": "mA",
    "liter_per_hour": "L/h",
    "ratio": "ratio",
    "count": "count",
}

# Convenience conversions for a US reader: SI unit -> (pint target, label).
_IMPERIAL = {
    "degree_Celsius": ("degF", "degF"),
    "kilometer_per_hour": ("mph", "mph"),
    "kilometer": ("mile", "mi"),
    "kilopascal": ("psi", "psi"),
}

_STATUS_HELP = {
    OBDStatus.NOT_CONNECTED: (
        "No ELM327 adapter answered on that port. Check the port name with list_adapters, that "
        "the adapter is plugged in, and that no other program (FORScan, Torque, a serial "
        "monitor) has the port open."
    ),
    OBDStatus.ELM_CONNECTED: (
        "The adapter answered but reports under 6 V on the OBD pin, so it is probably not "
        "plugged into the car's diagnostic socket."
    ),
    OBDStatus.OBD_CONNECTED: (
        "The adapter is plugged into the car and sees battery voltage, but no ECU answered. "
        "Turn the ignition to ON (engine running or not) and connect again."
    ),
    OBDStatus.CAR_CONNECTED: "Connected to the vehicle.",
}

# VIN position 10 -> model year, for the 1980-2009 cycle; +30 for 2010-2039.
_VIN_YEAR_CHARS = "ABCDEFGHJKLMNPRSTVWXY123456789"


class ObdError(RuntimeError):
    """A problem the caller can act on (not connected, bad argument, ...)."""


def lookup_dtc(code: str) -> dict[str, Any]:
    """Describe a trouble code from python-OBD's built-in generic table."""
    code = code.strip().upper()
    if not re.fullmatch(r"[PCBU][0-3][0-9A-F]{3}", code):
        raise ObdError(f"{code!r} is not a valid OBD-II code (expected e.g. P0171, U0100)")
    entry: dict[str, Any] = {"code": code}
    desc = DTC_TABLE.get(code, "")
    system = {"P": "powertrain", "C": "chassis", "B": "body", "U": "network"}[code[0]]
    generic = code[1] in "02" or (code[0] == "P" and code[1:3] in ("34", "35", "36", "37", "38", "39"))
    entry["system"] = system
    entry["scope"] = "generic (SAE)" if generic else "manufacturer-specific"
    if desc:
        entry["description"] = desc
    elif generic:
        entry["description"] = None
        entry["note"] = "No description in the built-in table."
    else:
        entry["description"] = None
        entry["note"] = (
            "Manufacturer-specific code: its meaning depends on the make, so look it up for "
            "this vehicle rather than trusting a generic list."
        )
    return entry


def _serialise(value: Any) -> Any:
    """Turn a python-OBD response value into JSON-friendly data."""
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        return round(value, 3)
    if hasattr(value, "magnitude") and hasattr(value, "units"):  # pint Quantity
        unit = str(value.units)
        out: dict[str, Any] = {
            "value": _serialise(float(value.magnitude)),
            "unit": _UNIT_NAMES.get(unit, unit),
        }
        if unit in _IMPERIAL:
            target, label = _IMPERIAL[unit]
            out["imperial"] = {"value": round(float(value.to(target).magnitude), 2), "unit": label}
        return out
    if isinstance(value, (bytes, bytearray)):
        return bytes(value).decode("ascii", "replace")
    if isinstance(value, tuple) and len(value) == 2 and isinstance(value[0], str) and re.fullmatch(
        r"[PCBU][0-3][0-9A-F]{3}", value[0]
    ):
        return lookup_dtc(value[0])
    if isinstance(value, (list, tuple)):
        return [_serialise(v) for v in value]
    return str(value)


def _strip_frame_byte(decoder):
    """Wrap a mode 01 decoder so it can read a mode 02 response.

    A mode 02 reply carries the freeze-frame number between the PID and the
    data (``42 0C 00 21 70``); mode 01 decoders expect ``41 0C 21 70``.
    """

    def decode(messages):
        for m in messages:
            m.data = m.data[:2] + m.data[3:]
        return decoder(messages)

    return decode


def _freeze_command(cmd: OBDCommand) -> OBDCommand:
    """Mode 02 counterpart of a mode 01 command, for freeze frame 0.

    python-OBD's own mode 02 commands omit the mandatory frame-number byte in
    the request and do not skip it in the reply, so we build correct ones.
    """
    return OBDCommand(
        "FREEZE_" + cmd.name,
        "Freeze frame: " + cmd.desc,
        b"02" + cmd.command[2:] + b"00",
        cmd.bytes + 1 if cmd.bytes else 0,
        _strip_frame_byte(cmd.decode),
        ECU.ALL,
        False,
    )


# Mode 0A is not in python-OBD; the reply has the same layout as mode 03.
# STN chips (OBDLink, vLinker) answer "STI" with their firmware ID; a real
# ELM327 or a clone answers "?". Either way it is harmless to ask.
STN_ID = OBDCommand("STN_ID", "STN firmware ID", b"STI", 0, raw_string, ECU.UNKNOWN, False)

PERMANENT_DTC = OBDCommand("GET_PERMANENT_DTC", "Get permanent DTCs", b"0A", 0, decode_dtc_list, ECU.ALL, False)


def _decode_ascii(messages):
    """Printable text from a mode 09 reply (VIN, calibration ID).

    python-OBD's own string decoder strips the characters ``0 1 2 x \\`` from
    both ends, which mangles any VIN that starts with 1 or 2 (every US-built
    Ford) or ends in 0. Here only the non-printable item-count and padding
    bytes are dropped.
    """
    data = messages[0].data[2:]
    text = "".join(chr(b) for b in data if 0x20 <= b <= 0x7E).strip()
    return text or None


VIN = OBDCommand("VIN", "Vehicle Identification Number", b"0902", 0, _decode_ascii, ECU.ALL, False)
CALIBRATION_ID = OBDCommand("CALIBRATION_ID", "Calibration ID", b"0904", 0, _decode_ascii, ECU.ALL, False)


def decode_vin_year(vin: str) -> int | None:
    """Model year from VIN position 10 (position 7 picks the 30-year cycle)."""
    if len(vin) != 17 or vin[9] not in _VIN_YEAR_CHARS:
        return None
    year = 1980 + _VIN_YEAR_CHARS.index(vin[9])
    # North American rule: a letter in position 7 means 2010 or later.
    return year + 30 if vin[6].isalpha() else year


def list_adapters() -> dict[str, Any]:
    """Serial ports that might be an OBD adapter, plus the non-serial options."""
    ports = []
    for p in sorted(list_ports.comports(), key=lambda p: p.device):
        if "Bluetooth-Incoming-Port" in p.device:
            continue  # macOS system port, present on every Mac; never an adapter
        text = f"{p.description} {p.manufacturer or ''} {p.hwid}".lower()
        kind = "serial"
        if "bluetooth" in text or "bthenum" in text:
            kind = "bluetooth"
        elif p.vid is not None:
            kind = "usb"
        ports.append(
            {
                "port": p.device,
                "kind": kind,
                "description": p.description,
                "manufacturer": p.manufacturer,
                "product": p.product,
                "usb_id": f"{p.vid:04X}:{p.pid:04X}" if p.vid is not None else None,
            }
        )
        if p.vid == FTDI_VID:
            ports[-1]["hint"] = (
                "FTDI USB-serial chip. The vLinker FS USB (generic profile, 115200 baud) and BMW "
                "K+DCAN cables (bmw profile) both use one, so the chip alone does not say which "
                "cable this is."
            )
    return {
        "serial_ports": ports,
        "other_options": {
            "wifi": f"connect(port='wifi') uses {WIFI_DEFAULT}; or pass 'wifi:<ip>:<port>' "
            "after joining the adapter's Wi-Fi network.",
            "simulator": "connect(port='sim') for a healthy simulated car, 'sim:lean' for one "
            "with lean codes stored. No hardware needed.",
        },
        "note": "A paired Bluetooth adapter shows two COM ports on Windows; the 'outgoing' one "
        "is the one that works. Windows cannot tell us which serial device is an OBD adapter, "
        "so if several ports are listed, choose the one that appears when the adapter is plugged in.",
    }


class ObdSession:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._conn: obd.OBD | None = None
        self._port: str | None = None
        self._freeze_cache: dict[str, OBDCommand] = {}

    # ---------------------------------------------------------- connection

    @staticmethod
    def resolve_port(port: str | None) -> str:
        """Map a user-facing port string to something pyserial can open."""
        port = (port or os.environ.get("OBD_MCP_PORT") or "").strip()
        if not port:
            # Only guess when exactly one USB or Bluetooth serial device is
            # present; built-in motherboard ports (COM1) are never an adapter.
            found = [p["port"] for p in list_adapters()["serial_ports"] if p["kind"] != "serial"]
            if len(found) == 1:
                return found[0]
            if not found:
                raise ObdError(
                    "No USB or Bluetooth serial adapter found. Plug in the USB adapter (or pair the "
                    "Bluetooth one) and check list_adapters, or use port='wifi' for a Wi-Fi adapter "
                    "or port='sim' for the simulator."
                )
            raise ObdError(
                "Several candidate ports found (" + ", ".join(found) + "). Pass the adapter's port "
                "explicitly; list_adapters shows what each one is."
            )
        low = port.lower()
        if low in ("sim", "simulator"):
            return sim.sim_url()
        if low.startswith(("sim:", "simulator:")):
            try:
                return sim.sim_url(low.split(":", 1)[1])
            except ValueError as e:
                raise ObdError(str(e)) from None
        if low == "wifi":
            return f"socket://{WIFI_DEFAULT}"
        if low.startswith("wifi:"):
            port = port[5:]
            low = port.lower()
        if re.fullmatch(r"[\w.-]+:\d{1,5}", port) and not low.startswith("com"):
            return f"socket://{port}"
        return port

    def connect(
        self,
        port: str | None = None,
        baudrate: int | None = None,
        protocol: str | None = None,
        timeout: float = 0.5,
        profile: str | None = None,
    ) -> dict[str, Any]:
        try:
            chosen = profiles.get(profile)
        except KeyError:
            raise ObdError(
                f"Unknown profile {profile!r}. Available: " + ", ".join(profiles.PROFILES)
            ) from None
        if not chosen.implemented:
            raise ObdError(
                f"The '{chosen.name}' profile ({chosen.title}) is not implemented yet. No port was "
                f"opened and nothing was sent. {chosen.notes[-1] if chosen.notes else ''}"
            )
        if baudrate is None and os.environ.get("OBD_MCP_BAUDRATE"):
            try:
                baudrate = int(os.environ["OBD_MCP_BAUDRATE"])
            except ValueError:
                raise ObdError("OBD_MCP_BAUDRATE must be a whole number such as 115200.") from None
        with self._lock:
            self.disconnect()
            target = self.resolve_port(port)
            if protocol is not None:
                protocol = protocol.strip().upper()
                if protocol not in list("123456789A"):
                    raise ObdError("protocol must be an ELM327 protocol number '1'-'9' or 'A' (6 = CAN 11-bit/500k)")
            try:
                # fast=False: no 'repeat last command' or frame-count tricks,
                # which cheap ELM327 clones often mishandle.
                conn = obd.OBD(target, baudrate=baudrate, protocol=protocol, fast=False, timeout=timeout)
            except Exception as e:  # bad URL, refused socket, ...
                raise ObdError(f"Could not open {target}: {e}") from e
            status = conn.status()
            if status == OBDStatus.NOT_CONNECTED:
                raise ObdError(f"{_STATUS_HELP[status]} (port: {target})")
            self._conn, self._port = conn, target
            return self.status()

    def disconnect(self) -> dict[str, Any]:
        with self._lock:
            was = self._conn is not None
            if self._conn is not None:
                try:
                    self._conn.close()
                finally:
                    self._conn, self._port = None, None
                    self._freeze_cache.clear()
            return {"connected": False, "was_connected": was}

    @property
    def simulated(self) -> bool:
        return bool(self._port and self._port.startswith(sim.URL_SCHEME + "://"))

    def _tag(self, result: dict[str, Any]) -> dict[str, Any]:
        """Mark simulator output so it is never mistaken for a real car."""
        if self.simulated:
            result["simulated"] = True
            result["simulated_note"] = "SIMULATED DATA from the built-in simulator, not from a real vehicle."
        return result

    def status(self) -> dict[str, Any]:
        with self._lock:
            conn = self._conn
            if conn is None:
                return {"connected": False, "status": "Not Connected", "hint": "Call connect first."}
            status = conn.status()
            out: dict[str, Any] = {
                "connected": status == OBDStatus.CAR_CONNECTED,
                "status": status,
                "hint": _STATUS_HELP.get(status, ""),
                "port": self._port,
                "profile": profiles.GENERIC.name,
            }
            if status != OBDStatus.NOT_CONNECTED:
                out["adapter"] = _serialise(conn.query(obd.commands.ELM_VERSION, force=True).value)
                out["battery_voltage"] = _serialise(conn.query(obd.commands.ELM_VOLTAGE, force=True).value)
                stn = conn.query(STN_ID, force=True).value
                if isinstance(stn, str) and stn.strip() and "?" not in stn:
                    out["adapter_chip"] = stn.strip()
            if status == OBDStatus.CAR_CONNECTED:
                out["protocol"] = {"id": conn.protocol_id(), "name": conn.protocol_name()}
                out["supported_sensor_count"] = len(self._supported_sensors())
            return self._tag(out)

    def _car(self) -> obd.OBD:
        conn = self._conn
        if conn is None:
            raise ObdError("Not connected. Call connect first (list_adapters shows the available ports).")
        status = conn.status()
        if status != OBDStatus.CAR_CONNECTED:
            raise ObdError(f"Not talking to the vehicle (status: {status}). {_STATUS_HELP.get(status, '')}")
        return conn

    # ------------------------------------------------------------- sensors

    def _supported_sensors(self) -> list[OBDCommand]:
        conn = self._conn
        if conn is None:
            return []
        cmds = [
            c
            for c in conn.supported_commands
            if c.mode == 1 and c.decode is not decode_pid_bitmap and c.name not in _NOT_SENSORS
        ]
        return sorted(cmds, key=lambda c: c.pid)

    def supported(self) -> dict[str, Any]:
        with self._lock:
            conn = self._car()
            sensors = [
                {"name": c.name, "pid": f"01{c.pid:02X}", "description": c.desc} for c in self._supported_sensors()
            ]
            other = sorted(
                c.name for c in conn.supported_commands if c.mode not in (1, 2) and c.mode is not None
            )
            return self._tag(
                {
                    "protocol": {"id": conn.protocol_id(), "name": conn.protocol_name()},
                    "sensors": sensors,
                    "other_supported_commands": other,
                }
            )

    def _resolve_sensor(self, name: str) -> OBDCommand:
        key = name.strip().upper().replace(" ", "_")
        if key == "ELM_VOLTAGE":
            return obd.commands.ELM_VOLTAGE
        if not obd.commands.has_name(key) or obd.commands[key].mode != 1:
            raise ObdError(f"Unknown sensor {name!r}. list_supported_sensors gives the valid names.")
        return obd.commands[key]

    def _read_one(self, conn: obd.OBD, cmd: OBDCommand) -> dict[str, Any]:
        if cmd is not obd.commands.ELM_VOLTAGE and not conn.supports(cmd):
            return {"description": cmd.desc, "supported": False}
        r = conn.query(cmd, force=True)
        if r.is_null():
            return {"description": cmd.desc, "supported": True, "error": "no data returned"}
        value = _serialise(r.value)
        out = {"description": cmd.desc}
        if isinstance(value, dict):
            out.update(value)
        else:
            out["value"] = value
        return out

    def read_sensors(self, names: list[str] | None = None) -> dict[str, Any]:
        with self._lock:
            conn = self._car()
            if names:
                cmds = [self._resolve_sensor(n) for n in names]
            else:
                cmds = [obd.commands[n] for n in DEFAULT_SENSORS if conn.supports(obd.commands[n])]
            return self._tag({"sensors": {c.name: self._read_one(conn, c) for c in cmds}})

    def monitor_sensors(self, names: list[str], duration_s: float = 10.0, interval_s: float = 0.5) -> dict[str, Any]:
        if not names:
            raise ObdError("Name at least one sensor to monitor.")
        if not 1 <= duration_s <= 60:
            raise ObdError("duration_s must be between 1 and 60 seconds.")
        if not 0.1 <= interval_s <= 10:
            raise ObdError("interval_s must be between 0.1 and 10 seconds.")
        with self._lock:
            conn = self._car()
            cmds = [self._resolve_sensor(n) for n in names]
            unsupported = [c.name for c in cmds if c is not obd.commands.ELM_VOLTAGE and not conn.supports(c)]
            cmds = [c for c in cmds if c.name not in unsupported]
            if not cmds:
                raise ObdError("None of those sensors are supported by this vehicle: " + ", ".join(unsupported))
            series: dict[str, list[Any]] = {c.name: [] for c in cmds}
            units: dict[str, str | None] = {c.name: None for c in cmds}
            times: list[float] = []
            start = time.monotonic()
            while True:
                tick = time.monotonic()
                times.append(round(tick - start, 2))
                for c in cmds:
                    r = conn.query(c, force=True)
                    v = None if r.is_null() else _serialise(r.value)
                    if isinstance(v, dict):
                        units[c.name] = v.get("unit")
                        v = v.get("value")
                    series[c.name].append(v)
                if time.monotonic() - start + interval_s > duration_s:
                    break
                time.sleep(max(0.0, interval_s - (time.monotonic() - tick)))
            summary = {}
            for name, values in series.items():
                nums = [v for v in values if isinstance(v, (int, float)) and not isinstance(v, bool)]
                entry: dict[str, Any] = {"unit": units[name], "samples": values}
                if nums:
                    entry.update(
                        min=min(nums), max=max(nums), mean=round(sum(nums) / len(nums), 3), first=nums[0], last=nums[-1]
                    )
                summary[name] = entry
            out = {
                "sample_count": len(times),
                "elapsed_s": round(time.monotonic() - start, 2),
                "sample_times_s": times,
                "sensors": summary,
            }
            if unsupported:
                out["unsupported"] = unsupported
            return self._tag(out)

    # --------------------------------------------------------------- codes

    def _dtc_query(self, conn: obd.OBD, cmd: OBDCommand) -> dict[str, Any]:
        r = conn.query(cmd, force=True)
        if not r.messages or r.value is None:
            return {"responded": False, "codes": []}
        return {"responded": True, "codes": _serialise(r.value)}

    def read_dtcs(self) -> dict[str, Any]:
        with self._lock:
            conn = self._car()
            out: dict[str, Any] = {}
            st = conn.query(obd.commands.STATUS, force=True)
            if not st.is_null():
                out["mil_on"] = bool(st.value.MIL)
                out["ecu_reported_dtc_count"] = int(st.value.DTC_count)
            out["stored"] = self._dtc_query(conn, obd.commands.GET_DTC)
            out["pending"] = self._dtc_query(conn, obd.commands.GET_CURRENT_DTC)
            out["permanent"] = self._dtc_query(conn, PERMANENT_DTC)
            if not out["permanent"]["responded"]:
                out["permanent"]["note"] = (
                    "No answer to mode 0A. Permanent codes were phased in around model year 2010, "
                    "so older vehicles normally do not support this."
                )
            if not out["stored"]["responded"]:
                out["stored"]["note"] = "No answer to mode 03; this is not the same as 'no codes'."
            out["meaning"] = {
                "stored": "confirmed faults (mode 03); these light the MIL",
                "pending": "faults seen in the current or last drive cycle, not yet confirmed (mode 07)",
                "permanent": "confirmed faults that only the ECU can erase after it sees the repair work (mode 0A)",
            }
            return self._tag(out)

    def _freeze(self, cmd: OBDCommand) -> OBDCommand:
        if cmd.name not in self._freeze_cache:
            self._freeze_cache[cmd.name] = _freeze_command(cmd)
        return self._freeze_cache[cmd.name]

    def read_freeze_frame(self) -> dict[str, Any]:
        with self._lock:
            conn = self._car()
            r = conn.query(self._freeze(obd.commands.FREEZE_DTC), force=True)
            # An ECU with nothing stored either stays silent or reports code 0000.
            if r.is_null() or r.value[0] == "P0000":
                return self._tag(
                    {"present": False, "note": "No freeze frame is stored (or the ECU did not answer mode 02)."}
                )
            out: dict[str, Any] = {"present": True, "trigger_code": _serialise(r.value), "frame": 0}

            # Ask which PIDs the frame holds so we do not wait out a timeout
            # on each absent one; fall back to the mode 01 list if unanswered.
            wanted: set[int] | None = set()
            for base in (0x00, 0x20, 0x40):
                getter = obd.commands[1][base]
                bitmap = conn.query(self._freeze(getter), force=True)
                if bitmap.is_null():
                    if base == 0:
                        wanted = None
                    break
                wanted.update(base + i + 1 for i, bit in enumerate(bitmap.value) if bit)
                if base + 0x20 not in wanted:
                    break
            data = {}
            for cmd in self._supported_sensors():
                if wanted is not None and cmd.pid not in wanted:
                    continue
                fr = conn.query(self._freeze(cmd), force=True)
                if fr.is_null():
                    continue
                value = _serialise(fr.value)
                entry = {"description": cmd.desc}
                if isinstance(value, dict):
                    entry.update(value)
                else:
                    entry["value"] = value
                data[cmd.name] = entry
            out["sensors"] = data
            out["note"] = "Snapshot the ECU saved at the moment the trigger code set."
            return self._tag(out)

    def read_readiness(self) -> dict[str, Any]:
        with self._lock:
            conn = self._car()
            st = conn.query(obd.commands.STATUS, force=True)
            if st.is_null():
                raise ObdError("The ECU did not answer the monitor status request (mode 01 PID 01).")
            status = st.value
            names = [n for n in obd.codes.BASE_TESTS + obd.codes.SPARK_TESTS + obd.codes.COMPRESSION_TESTS if n]
            monitors, incomplete = [], []
            for name in names:
                test = getattr(status, name, None)
                if test is None or not test.available:
                    continue
                monitors.append({"monitor": name, "complete": bool(test.complete)})
                if not test.complete:
                    incomplete.append(name)
            out: dict[str, Any] = {
                "mil_on": bool(status.MIL),
                "ecu_reported_dtc_count": int(status.DTC_count),
                "ignition_type": status.ignition_type,
                "monitors": monitors,
                "incomplete_monitors": incomplete,
                "all_monitors_complete": not incomplete,
            }
            since = {}
            for name in ("DISTANCE_SINCE_DTC_CLEAR", "WARMUPS_SINCE_DTC_CLEAR", "DISTANCE_W_MIL"):
                cmd = obd.commands[name]
                if conn.supports(cmd):
                    since[name] = self._read_one(conn, cmd)
            if since:
                out["since_codes_cleared"] = since
            out["note"] = (
                "Incomplete monitors plus a low distance/warm-up count since clear usually mean "
                "codes were cleared (or the battery disconnected) recently. How many incomplete "
                "monitors an emissions test allows depends on the state and model year."
            )
            return self._tag(out)

    def vehicle_info(self) -> dict[str, Any]:
        with self._lock:
            conn = self._car()
            out: dict[str, Any] = {"protocol": {"id": conn.protocol_id(), "name": conn.protocol_name()}}
            r = conn.query(VIN, force=True)
            vin = None if r.is_null() else str(r.value).upper()
            out["vin"] = vin
            if vin:
                out["model_year_from_vin"] = decode_vin_year(vin)
                out["world_manufacturer_id"] = vin[:3]
            else:
                out["vin_note"] = "The ECU did not report a VIN over mode 09 (not mandatory on older vehicles)."
            if conn.supports(obd.commands.CALIBRATION_ID):
                cal = conn.query(CALIBRATION_ID, force=True)
                if not cal.is_null():
                    out["calibration_id"] = cal.value
            for name in ("OBD_COMPLIANCE", "FUEL_TYPE"):
                cmd = obd.commands[name]
                if conn.supports(cmd):
                    val = conn.query(cmd, force=True)
                    if not val.is_null():
                        out[name.lower()] = _serialise(val.value)
            out["adapter"] = _serialise(conn.query(obd.commands.ELM_VERSION, force=True).value)
            out["battery_voltage"] = _serialise(conn.query(obd.commands.ELM_VOLTAGE, force=True).value)
            return self._tag(out)

    def clear_dtcs(self, confirm: bool = False) -> dict[str, Any]:
        consequences = [
            "erases stored and pending trouble codes and turns the MIL off",
            "erases the freeze frame, which is the only record of conditions when the fault set",
            "resets every readiness monitor to incomplete; the car can fail an emissions test until "
            "they re-run, which can take days of mixed driving",
            "resets learned fuel trims on many vehicles",
            "does not fix anything: a real fault will set the code again",
        ]
        if confirm is not True:
            return self._tag(
                {
                    "cleared": False,
                    "reason": "Nothing was sent to the vehicle. Call again with confirm=true to clear.",
                    "consequences": consequences,
                }
            )
        with self._lock:
            conn = self._car()
            before = {
                "codes": self.read_dtcs(),
                "freeze_frame": self.read_freeze_frame(),
                "readiness": self.read_readiness(),
            }
            warnings = []
            rpm = conn.query(obd.commands.RPM, force=True)
            if not rpm.is_null() and float(rpm.value.magnitude) > 0:
                warnings.append(
                    "Engine was running. The standard expects key on, engine off for a clear; "
                    "some ECUs ignore the request while running."
                )
            r = conn.query(obd.commands.CLEAR_DTC, force=True)
            acknowledged = bool(r.messages) and any(m.parsed() for m in r.messages)
            after = self.read_dtcs()
            remaining = len(after["stored"]["codes"]) + len(after["pending"]["codes"])
            out = {
                "cleared": acknowledged and remaining == 0,
                "ecu_acknowledged": acknowledged,
                "before": before,
                "after": after,
                "consequences": consequences,
            }
            if after["permanent"]["codes"]:
                warnings.append("Permanent codes remain; a scan tool cannot erase them.")
            if acknowledged and remaining:
                warnings.append("Codes are still present after the clear: the fault is active right now.")
            if warnings:
                out["warnings"] = warnings
            return self._tag(out)
