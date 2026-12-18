"""MCP server (stdio) exposing an OBD-II adapter to an MCP client."""

from __future__ import annotations

import functools
import logging
import os
from typing import Annotated, Any

import anyio
import obd
from mcp.server.mcpserver import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from mcp.types import ToolAnnotations
from pydantic import Field

from . import profiles as _profiles
from . import session as _session
from .session import ObdError, ObdSession

INSTRUCTIONS = """\
Reads live data and diagnostic trouble codes from a car through an ELM327 OBD-II adapter.

Two connection profiles exist (see list_profiles): "generic" (any OBD-II car through an
ELM327-compatible adapter; the default) and "bmw" (BMW-native diagnostics through a K+DCAN
cable; declared but not implemented yet, so say so rather than improvising).

Typical flow: list_adapters -> connect -> read_trouble_codes / read_freeze_frame /
read_sensors / monitor_sensors -> disconnect. The ignition must be ON for the car to answer.

Only generic (SAE J1979) engine/emissions data is available: no ABS, airbag, body or
manufacturer-specific modules. Results marked "simulated": true come from the built-in
simulator, not a real vehicle; say so when reporting them.

clear_trouble_codes erases diagnostic evidence. Read and report codes and the freeze frame
first, and only clear when the user has explicitly asked for it.
"""

mcp = MCPServer("obd-mcp", instructions=INSTRUCTIONS, version="0.1.0")
session = ObdSession()

READ = ToolAnnotations(readOnlyHint=True, destructiveHint=False, openWorldHint=False)
STATE = ToolAnnotations(readOnlyHint=False, destructiveHint=False, idempotentHint=True, openWorldHint=False)
DESTRUCTIVE = ToolAnnotations(readOnlyHint=False, destructiveHint=True, idempotentHint=False, openWorldHint=False)


async def _run(fn, *args, **kwargs) -> dict[str, Any]:
    """Run blocking serial work off the event loop.

    ObdError is a problem the user can fix, so its text is passed to the client;
    any other exception is treated by the SDK as a crash and kept server-side.
    """
    try:
        return await anyio.to_thread.run_sync(functools.partial(fn, *args, **kwargs))
    except ObdError as e:
        raise ToolError(str(e)) from e


@mcp.tool(annotations=READ)
async def list_adapters() -> dict[str, Any]:
    """List serial (USB / Bluetooth COM) ports that could be an OBD-II adapter, and explain the Wi-Fi and simulator options. Does not open any port."""
    return await _run(_session.list_adapters)


@mcp.tool(annotations=READ)
async def list_profiles() -> dict[str, Any]:
    """List the connection profiles (generic OBD-II, BMW native), which adapter each needs, what each can and cannot reach, and whether it is implemented."""
    return {"default": "generic", "profiles": [p.describe() for p in _profiles.PROFILES.values()]}


@mcp.tool(annotations=STATE)
async def connect(
    port: Annotated[
        str | None,
        Field(
            description="Where the adapter is: a serial port ('COM5'), 'wifi' or 'wifi:192.168.0.10:35000' "
            "for a Wi-Fi adapter, 'sim' or 'sim:lean' for the built-in simulator. Omit to use the "
            "OBD_MCP_PORT environment variable, or the only serial port present."
        ),
    ] = None,
    baudrate: Annotated[
        int | None,
        Field(description="Serial baud rate. Omit to auto-detect (115200, then 38400 and 9600, are tried first)."),
    ] = None,
    protocol: Annotated[
        str | None,
        Field(description="ELM327 protocol number to force, '1'-'9' or 'A' (6 = CAN 11-bit 500k). Omit to auto-detect."),
    ] = None,
    timeout: Annotated[
        float, Field(description="Seconds to wait for the adapter during baud detection.", gt=0, le=10)
    ] = 0.5,
    profile: Annotated[
        str,
        Field(description="Connection profile: 'generic' (standard OBD-II, any make) or 'bmw' (not implemented yet)."),
    ] = "generic",
) -> dict[str, Any]:
    """Open the OBD-II adapter and connect to the car's ECU. Reports the detected protocol, adapter version and battery voltage. Ignition must be ON. Replaces any existing connection. Takes several seconds."""
    return await _run(session.connect, port, baudrate, protocol, timeout, profile)


@mcp.tool(annotations=STATE)
async def disconnect() -> dict[str, Any]:
    """Close the adapter connection and release the port so other programs can use it."""
    return await _run(session.disconnect)


@mcp.tool(annotations=READ)
async def connection_status() -> dict[str, Any]:
    """Report whether an adapter and vehicle are connected, the OBD protocol in use, adapter version and battery voltage."""
    return await _run(session.status)


@mcp.tool(annotations=READ)
async def list_supported_sensors() -> dict[str, Any]:
    """List the live-data sensors (mode 01 PIDs) this vehicle says it supports, with the names to pass to read_sensors, plus the detected protocol."""
    return await _run(session.supported)


@mcp.tool(annotations=READ)
async def read_sensors(
    names: Annotated[
        list[str] | None,
        Field(
            description="Sensor names such as ['RPM', 'COOLANT_TEMP', 'SHORT_FUEL_TRIM_1']. Omit for a "
            "standard snapshot (RPM, speed, temperatures, load, MAF, fuel trims, O2 sensors, voltage)."
        ),
    ] = None,
) -> dict[str, Any]:
    """Read current live sensor values once. Values are metric, with an imperial conversion where useful."""
    return await _run(session.read_sensors, names)


@mcp.tool(annotations=READ)
async def monitor_sensors(
    names: Annotated[list[str], Field(description="Sensor names to sample, e.g. ['RPM', 'O2_B1S1', 'SHORT_FUEL_TRIM_1'].")],
    duration_s: Annotated[float, Field(description="How long to sample, 1-60 seconds.", ge=1, le=60)] = 10.0,
    interval_s: Annotated[float, Field(description="Target time between samples, 0.1-10 seconds.", ge=0.1, le=10)] = 0.5,
) -> dict[str, Any]:
    """Sample sensors repeatedly over a short window and return every sample plus min/max/mean. Use it to watch something change, e.g. O2 sensor switching or fuel trims while the user revs the engine. Blocks for duration_s."""
    return await _run(session.monitor_sensors, names, duration_s, interval_s)


@mcp.tool(annotations=READ)
async def read_trouble_codes() -> dict[str, Any]:
    """Read diagnostic trouble codes: stored (mode 03), pending (mode 07) and permanent (mode 0A), with descriptions and whether the check-engine light (MIL) is commanded on. Read-only."""
    return await _run(session.read_dtcs)


@mcp.tool(annotations=READ)
async def read_freeze_frame() -> dict[str, Any]:
    """Read the freeze frame (mode 02): the code that triggered it and the sensor values the ECU saved at that moment."""
    return await _run(session.read_freeze_frame)


@mcp.tool(annotations=READ)
async def read_readiness_monitors() -> dict[str, Any]:
    """Read emissions readiness monitors (complete / incomplete), MIL state, and distance and warm-ups since codes were last cleared."""
    return await _run(session.read_readiness)


@mcp.tool(annotations=READ)
async def read_vehicle_info() -> dict[str, Any]:
    """Read the VIN and calibration ID (mode 09) where the vehicle supports them, plus protocol, OBD standard and adapter details."""
    return await _run(session.vehicle_info)


@mcp.tool(annotations=READ)
async def lookup_trouble_code(
    code: Annotated[str, Field(description="An OBD-II code such as 'P0171'.")],
) -> dict[str, Any]:
    """Describe a trouble code from the built-in generic table. Works offline with no car connected. Manufacturer-specific codes (P1xxx etc.) are flagged rather than guessed."""
    return await _run(_session.lookup_dtc, code)


@mcp.tool(annotations=DESTRUCTIVE)
async def clear_trouble_codes(
    confirm: Annotated[
        bool,
        Field(
            description="Must be true to send the clear. Only pass true when the user has explicitly "
            "asked to clear codes after seeing them."
        ),
    ] = False,
) -> dict[str, Any]:
    """DESTRUCTIVE: clear trouble codes (mode 04). Erases stored and pending codes AND the freeze frame, turns the MIL off and resets all readiness monitors to incomplete. Nothing is sent unless confirm=true. Returns the codes, freeze frame and readiness as they were just before clearing. Best done key ON, engine OFF."""
    return await _run(session.clear_dtcs, confirm)


def main() -> None:
    # stdout carries the MCP protocol, so all logging must stay on stderr
    # (python-OBD's own handler already writes there).
    level = os.environ.get("OBD_MCP_LOG_LEVEL", "WARNING").upper()
    logging.basicConfig(level=level)
    obd.logger.setLevel(level)
    try:
        mcp.run("stdio")
    finally:
        session.disconnect()


if __name__ == "__main__":
    main()
