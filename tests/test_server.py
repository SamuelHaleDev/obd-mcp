"""The MCP surface, driven by the SDK client in-process and over stdio."""

import os
import sys

import anyio
from mcp import Client, StdioServerParameters

from obd_mcp.server import mcp

EXPECTED_TOOLS = {
    "list_adapters", "list_profiles", "connect", "disconnect", "connection_status", "list_supported_sensors",
    "read_sensors", "monitor_sensors", "read_trouble_codes", "read_freeze_frame",
    "read_readiness_monitors", "read_vehicle_info", "lookup_trouble_code", "clear_trouble_codes",
}  # fmt: skip


def run(coro_fn):
    return anyio.run(coro_fn)


def test_tools_listed_with_annotations():
    async def main():
        async with Client(mcp) as client:
            tools = {t.name: t for t in (await client.list_tools()).tools}
            assert set(tools) == EXPECTED_TOOLS
            clear = tools["clear_trouble_codes"]
            assert clear.annotations.destructive_hint is True
            assert clear.annotations.read_only_hint is False
            assert clear.input_schema["properties"]["confirm"]["default"] is False
            assert "DESTRUCTIVE" in clear.description
            assert tools["read_trouble_codes"].annotations.read_only_hint is True
            assert all(t.description for t in tools.values())

    run(main)


def test_diagnose_flow_in_process():
    async def main():
        async with Client(mcp) as client:
            before = await client.call_tool("read_trouble_codes", {})
            assert before.is_error is True
            assert "Call connect first" in before.content[0].text

            conn = await client.call_tool("connect", {"port": "sim:lean"})
            assert conn.is_error is False
            assert conn.structured_content["protocol"]["name"] == "ISO 15765-4 (CAN 11/500)"
            assert conn.structured_content["simulated"] is True

            dtcs = (await client.call_tool("read_trouble_codes", {})).structured_content
            assert [c["code"] for c in dtcs["stored"]["codes"]] == ["P0171", "P0174"]

            refused = (await client.call_tool("clear_trouble_codes", {})).structured_content
            assert refused["cleared"] is False
            still = (await client.call_tool("read_trouble_codes", {})).structured_content
            assert len(still["stored"]["codes"]) == 2

            cleared = (await client.call_tool("clear_trouble_codes", {"confirm": True})).structured_content
            assert cleared["cleared"] is True

            bad = await client.call_tool("read_sensors", {"names": ["NOPE"]})
            assert bad.is_error is True and "Unknown sensor" in bad.content[0].text

            off = (await client.call_tool("disconnect", {})).structured_content
            assert off == {"connected": False, "was_connected": True}

    run(main)


def test_stdio_subprocess():
    """Start the real server process the way Claude does and talk to it over stdio."""

    async def main():
        params = StdioServerParameters(
            command=sys.executable,
            args=["-m", "obd_mcp"],
            env={**os.environ, "OBD_MCP_PORT": "sim"},
        )
        async with Client(params) as client:
            tools = {t.name for t in (await client.list_tools()).tools}
            assert tools == EXPECTED_TOOLS
            conn = await client.call_tool("connect", {})  # port comes from OBD_MCP_PORT
            assert conn.structured_content["port"] == "obdsim://healthy"
            sensors = (await client.call_tool("read_sensors", {"names": ["RPM"]})).structured_content
            assert 650 < sensors["sensors"]["RPM"]["value"] < 850
            code = (await client.call_tool("lookup_trouble_code", {"code": "P0420"})).structured_content
            assert "Catalyst" in code["description"]

    run(main)
