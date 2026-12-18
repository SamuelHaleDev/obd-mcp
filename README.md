# obd-mcp

An MCP server that lets Claude talk to a car through an ELM327-style OBD-II adapter:
live sensor data, trouble codes, freeze frame, readiness monitors and VIN, so Claude can
help diagnose the car while you are sitting in it with a laptop.

It runs locally over stdio. A built-in simulator means everything works (and is tested)
with no car attached.

Status: v0.1, first cut. It has been run against the simulator only, **not yet against a
real vehicle**. See [What has and has not been verified](#what-has-and-has-not-been-verified).

## Tools

| Tool | What it does |
| --- | --- |
| `list_adapters` | Lists USB / Bluetooth serial ports and explains the Wi-Fi and simulator options. Opens nothing. |
| `list_profiles` | The connection profiles (generic OBD-II, BMW native), what each needs and can reach. |
| `connect` | Opens the adapter and the car's ECU. Reports protocol, adapter version, battery voltage. Takes a `profile` (default `generic`). |
| `disconnect` | Closes the port so other programs (FORScan etc.) can use it. |
| `connection_status` | Connected or not, protocol, voltage. |
| `list_supported_sensors` | The mode 01 PIDs this car says it supports. |
| `read_sensors` | One reading of named sensors, or a standard snapshot (RPM, temps, load, MAF, fuel trims, O2, voltage). |
| `monitor_sensors` | Samples sensors for up to 60 s and returns every sample plus min / max / mean. |
| `read_trouble_codes` | Stored (mode 03), pending (07) and permanent (0A) codes with descriptions, and MIL state. |
| `read_freeze_frame` | The code that triggered the freeze frame and the sensor values saved with it (mode 02). |
| `read_readiness_monitors` | Monitor complete / incomplete, plus distance and warm-ups since codes were cleared. |
| `read_vehicle_info` | VIN and calibration ID (mode 09), OBD standard, adapter details. |
| `lookup_trouble_code` | Offline description of a code. Manufacturer-specific codes are flagged, not guessed. |
| `clear_trouble_codes` | **Destructive.** Clears codes (mode 04). Does nothing unless `confirm=true`. |

`clear_trouble_codes` erases the freeze frame and resets every readiness monitor, so it is
a separate tool that refuses to act without `confirm=true`, and it returns the codes,
freeze frame and readiness state as they were just before the clear.

Every result that comes from the simulator carries `"simulated": true`.

## Install

Needs Python 3.10 - 3.13 on the computer the adapter is plugged into. That rules out
Windows 7: the last Python that runs on it is 3.8, and the MCP SDK needs 3.10 or newer.
Windows 10 / 11, macOS and Linux are fine.

```
git clone https://github.com/SamuelHaleDev/obd-mcp.git
```

### Windows

Needs Python 3.10 - 3.13. Developed and tested on 3.12; 3.14 is excluded only because it is untested with python-OBD's pinned dependencies.

```powershell
cd obd-mcp
```

```powershell
py -3.12 -m venv .venv
```

```powershell
.venv\Scripts\python -m pip install -e ".[dev]"
```

Run the tests (simulator only, about 20 seconds):

```powershell
.venv\Scripts\python -m pytest
```

### macOS

```
cd obd-mcp
python3 -m venv .venv
.venv/bin/python -m pip install -e ".[dev]"
.venv/bin/python -m pytest
```

A USB adapter appears as `/dev/cu.usbserial-XXXX`; `list_adapters` shows the exact name.
macOS has had a built-in FTDI driver for years, so FTDI-based adapters normally need no
driver install. This path has not been tested yet.

## Register with Claude

### Claude Code

```powershell
claude mcp add --scope user obd -- "C:\path\to\obd-mcp\.venv\Scripts\python.exe" -m obd_mcp
```

Use the full path to the venv's Python (on macOS: `/path/to/obd-mcp/.venv/bin/python`).
To make `connect` default to a port, add `-e OBD_MCP_PORT=COM5` (or `sim`) before the name.
Check it with `claude mcp list`. In the desktop app's Code tab, start a new session after
adding it.

### Claude Desktop (chat)

Settings -> Developer -> Edit Config opens `claude_desktop_config.json`. Add:

```json
{
  "mcpServers": {
    "obd": {
      "command": "C:\\path\\to\\obd-mcp\\.venv\\Scripts\\python.exe",
      "args": ["-m", "obd_mcp"],
      "env": { "OBD_MCP_PORT": "sim" }
    }
  }
}
```

Then fully quit and reopen Claude Desktop. Remove the `env` line, or set it to your COM
port, once you have an adapter.

### Try it with no car

Ask Claude: *"Connect to the OBD simulator with the lean scenario and tell me what's wrong
with the car."* `sim` is a healthy car; `sim:lean` has P0171 / P0174 stored, a pending
P0300, a freeze frame and high fuel trims.

## Configuration

| Environment variable | Meaning |
| --- | --- |
| `OBD_MCP_PORT` | Default for `connect` when no port is given: `COM5`, `wifi`, `wifi:192.168.0.10:35000`, `sim`, `sim:lean`. |
| `OBD_MCP_BAUDRATE` | Fixed serial baud rate, e.g. `115200`. Without it the rate is auto-detected (115200, 38400, 9600, then others). |
| `OBD_MCP_LOG_LEVEL` | `DEBUG` shows every byte exchanged with the adapter on stderr. Default `WARNING`. |

With no port given and no `OBD_MCP_PORT`, `connect` picks the adapter only if exactly one
USB or Bluetooth serial device is present. It never probes built-in ports such as COM1.

## Connection profiles

A profile pairs an adapter with a diagnostic language. `connect(profile=...)` selects one;
`list_profiles` describes them.

| Profile | Adapter | Reaches | Status |
| --- | --- | --- | --- |
| `generic` (default) | ELM327-compatible (vLinker FS USB, OBDLink, clones) | The engine / emissions computer of any OBD-II car, any make | Implemented |
| `bmw` | BMW K+DCAN USB cable | Individual BMW modules (DME, transmission, ABS/DSC, airbag, cluster, body) | **Placeholder.** Selecting it opens no port and returns an explanation. |

The two cables are not interchangeable. The vLinker FS has a chip that interprets
ELM327 / STN commands and does the protocol work. A K+DCAN cable is a bare USB-to-K-line
level shifter with no interpreter, so software has to speak BMW's protocol itself, byte by
byte. That is why BMW access is a separate backend rather than a flag on the generic one.

### Your adapter: Vgate vLinker FS USB

- USB-serial through an FTDI chip, so it appears as a COM port; the driver is FTDI's VCP
  driver (Windows 11 usually installs it automatically).
- Ships at 115200 baud, which is the first rate the server tries.
- One third-party source says it is built on an STN1170 chip; Vgate does not publish this.
  `connect` asks the adapter (`STI`) and reports `adapter_chip` if it is an STN, so the
  first real connection will answer it.
- It switches between Ford HS-CAN and MS-CAN electronically, which is what makes it a
  FORScan adapter. This server does not use MS-CAN yet (see below), so today it behaves
  as a fast, reliable generic OBD-II adapter. FORScan itself remains the tool for Ford
  module work, and it must be closed while this server has the port.

### BMW profile: what is known and what is not

Target car: 2003 BMW 325i (E46, M54B25, automatic), currently not running, so only
ignition-on, engine-off testing is possible.

Checked:

- K+DCAN cables are FTDI FT232-based USB-serial cables. The usual Windows setup is the FTDI
  VCP driver with the port's latency timer set to 1 ms.
- Cables with a switch join OBD pins 7 and 8 in the K-line position, which is the one for
  K-line cars (roughly pre-03/2007, so the E46); the other position is for D-CAN cars.
  Sellers do not label the switch consistently, so the reliable test is which position
  lets body modules answer.
- BMW's own stack (EDIABAS / INPA and the per-module description files) is proprietary
  BMW software. It is widely passed around but not licensed for redistribution, so this
  project will not depend on or bundle it.
- [EdiabasLib](https://github.com/uholeschak/ediabaslib) is an open-source (GPL-3.0)
  reimplementation of the EDIABAS interpreter, but it still needs BMW's description files,
  and GPL-3.0 code cannot be combined with python-OBD's GPL-2.0-only code in one program.

Not yet confirmed (do not rely on these):

- Which protocol each module on this car speaks (BMW's older DS2 or KWP2000). This decides
  the framing, baud rate and parity, and it differs per module.
- Whether a 05/2003 car still has the round 20-pin connector under the bonnet or only the
  16-pin socket in the cabin. One vendor says cars with the 20-pin connector must use it.
- The transmission (ZF 5HP19 or GM 5L40-E), which changes the transmission module.

Realistic plan: implement the K-line protocols directly (they are simple serial framing),
starting read-only with module identification and fault memory for the engine computer,
then other modules. Anything that writes (coding, adaptation resets, actuator tests) stays
out until read-only access is proven on the car, and will need an explicit `confirm`.
BMW-specific fault code descriptions are a separate problem: the generic table does not
cover them, and BMW's own tables are part of the proprietary files.

In the meantime the generic profile works on the BMW through the vLinker FS, for engine
codes and live data only (key on, engine off is enough to read codes).

## Adapters

The server drives the adapter through a serial port, so:

| Adapter | Works? | Port to pass |
| --- | --- | --- |
| USB ELM327-compatible (vLinker FS USB, OBDLink SX / EX, FTDI / CH340 cables) | Yes. The simplest option on a laptop. | `COM5` (whatever Device Manager shows) |
| BMW K+DCAN cable | Not with the generic profile: it is not an ELM327. Reserved for the `bmw` profile. | - |
| Classic Bluetooth ELM327 (OBDLink LX / MX+, most clones) | Yes, once paired in Windows. Use the *outgoing* COM port. | `COM7` |
| Wi-Fi ELM327 | Yes. Join the adapter's Wi-Fi network first. | `wifi` or `wifi:<ip>:<port>` |
| Bluetooth LE only (OBDLink CX, "BLE 4.0" dongles) | No. They do not present a COM port on Windows. | - |

Cheap clones labelled "v2.1" are widely reported to drop some protocols and commands. For
a CAN car such as the Escape most of them still work, but a USB cable with a genuine FTDI
chip, or an OBDLink, removes a variable when something does not connect.

## Testing on a real car: 2007 Ford Escape

What to expect, and how sure that is:

- **Protocol:** ISO 15765-4 CAN, 11-bit, 500 kbaud (ELM327 protocol 6) is expected. The
  evidence is a user-reported 2005 Escape 3.0 V6 on that protocol; 2005-2007 are the same
  generation refresh. I found no 2007-specific listing, so treat it as likely rather than
  confirmed. `connect` auto-detects and reports the protocol, which settles it. If it
  reports J1850 PWM instead (the older Ford protocol), the adapter and python-OBD handle
  that too, but that path is not covered by the simulator.
- **Generic requests work with any ELM327:** modes 01 (live data), 02 (freeze frame),
  03 / 07 (stored / pending codes), 04 (clear) and 09 (VIN) are the legally required
  OBD-II services and need nothing Ford-specific.
- **Mode 0A (permanent codes)** was phased in around model year 2010, so expect "no
  answer" on a 2007. The tool reports that rather than failing.
- **VIN over mode 09** was not mandatory before roughly 2005, and support on a 2007 Ford
  is likely but unverified.
- **Out of scope for v1:** Ford-specific enhanced PIDs (mode 22: transmission temperature,
  misfire counters per cylinder, etc.) and every module that is not the engine computer.
  ABS, airbag, instrument cluster and body modules on these Fords sit on the medium-speed
  CAN bus (DLC pins 3 and 11), which a standard ELM327 cannot reach; the vLinker FS can
  reach that bus, but this server does not drive it yet. Use FORScan for those modules.

Steps:

1. Plug the adapter into the diagnostic socket (under the dash on the driver's side)
   and into the laptop. For USB, check Device Manager -> Ports for the COM number;
   install the FTDI or CH340 driver if the device shows up without one.
2. Turn the key to ON. Engine off is fine for codes; start it for live data.
3. Close anything else using the port (FORScan, Torque, a serial terminal).
4. Ask Claude: *"List OBD adapters, connect, and read the trouble codes and freeze frame."*
5. For live diagnosis: *"Monitor the upstream O2 sensors and short-term fuel trims for 20
   seconds while I hold 2000 rpm."*

If `connect` fails, the error says which stage failed: no adapter on the port, adapter
found but not plugged into the car (under 6 V), or adapter plugged in but no ECU answer
(ignition off). Setting `OBD_MCP_LOG_LEVEL=DEBUG` shows the raw exchange.

Do not use this while driving; have a passenger run the laptop or use `monitor_sensors`
parked.

## What has and has not been verified

Verified (automated tests, simulator):

- The server starts over stdio and lists its tools; a client can connect and call them.
- The full python-OBD stack parses the simulator's ELM327 output: protocol detection,
  supported-PID discovery, single and multi-frame CAN replies, modes 01 / 02 / 03 / 04 /
  07 / 09 / 0A.
- `clear_trouble_codes` sends nothing without `confirm=true`.

Not verified:

- Any real adapter or vehicle. The simulator was written from the ELM327 and OBD-II
  standards, not from a capture of a real car, so real-world quirks will show up.
- J1850 / ISO 9141 / KWP vehicles (which is where a pre-CAN car like the 2003 BMW E46 falls). The simulator only
  models CAN. Freeze-frame and VIN decoding on those protocols is the most likely to need
  fixes.
- Wi-Fi and Bluetooth adapters.
- The `bmw` profile, which does nothing yet.

## How it works

- [`src/obd_mcp/server.py`](src/obd_mcp/server.py): the MCP tools (MCP Python SDK 2.x, `MCPServer`).
- [`src/obd_mcp/session.py`](src/obd_mcp/session.py): one blocking connection built on
  [python-OBD](https://github.com/brendan-w/python-OBD), which handles the ELM327 handshake,
  protocol parsing and PID decoding. Two python-OBD shortcomings are worked around here:
  its mode 02 commands omit the freeze-frame number byte, and its VIN decoder strips
  leading `1` / `2` and trailing `0` characters (which would mangle any US-built Ford VIN).
- [`src/obd_mcp/sim/`](src/obd_mcp/sim): a byte-level ELM327 + single-ECU CAN vehicle
  simulator, registered with pyserial as the `obdsim://` URL scheme so the real
  python-OBD code path runs against it.

Python and python-OBD were chosen because python-OBD already covers the ELM327 protocol
variants, around 100 PID decoders and a generic DTC table, and the official MCP SDK is
Python.

## Licence

GPL-2.0-only, because python-OBD is GPL-2.0-only and this imports it. See [LICENSE](LICENSE).
