"""The simulated ELM327 at the wire level, without python-OBD in the way."""

import pytest
import serial

from obd_mcp import sim
from obd_mcp.sim.vehicle import SimElm327, SimVehicle, _dtc_bytes, isotp_frames


def elm(scenario="healthy"):
    e = SimElm327(SimVehicle(scenario))
    for cmd in ("ATE0", "ATH1", "ATSP6"):
        e.handle(cmd)
    return e


def test_dtc_encoding():
    assert _dtc_bytes("P0171") == bytes([0x01, 0x71])
    assert _dtc_bytes("U0100") == bytes([0xC1, 0x00])
    assert _dtc_bytes("C1234") == bytes([0x52, 0x34])


def test_isotp_single_and_multi_frame():
    assert isotp_frames(bytes([0x41, 0x0D, 0x00])) == [bytes([0x03, 0x41, 0x0D, 0, 0, 0, 0, 0])]
    frames = isotp_frames(bytes(range(20)))
    assert frames[0][:2] == bytes([0x10, 20])
    assert [f[0] for f in frames[1:]] == [0x21, 0x22]
    assert all(len(f) == 8 for f in frames)


def test_reset_and_echo():
    e = SimElm327(SimVehicle())
    assert e.handle("ATZ") == "ATZ\r\rELM327 v1.5\r\r>"
    assert e.handle("ATE0") == "ATE0\rOK\r\r>"
    assert e.handle("ATI") == "ELM327 v1.5\r\r>"


def test_rpm_frame_with_headers():
    line = elm().handle("010C").split("\r")[0]
    parts = line.split(" ")
    assert parts[:4] == ["7E8", "04", "41", "0C"]
    rpm = (int(parts[4], 16) * 256 + int(parts[5], 16)) / 4
    assert 650 < rpm < 850


def test_auto_protocol_search():
    e = SimElm327(SimVehicle())
    e.handle("ATE0")
    assert e.handle("ATDPN") == "A0\r\r>"
    assert e.handle("0100").startswith("SEARCHING...\r")
    assert e.handle("ATDPN") == "A6\r\r>"


def test_wrong_protocol_and_unsupported_pid():
    e = elm()
    assert e.handle("01FF") == "NO DATA\r\r>"
    e.handle("ATSP3")
    assert e.handle("0100") == "UNABLE TO CONNECT\r\r>"


def test_bare_cr_repeats_last_command():
    e = elm()
    first = e.handle("0105")
    assert e.handle("") == first


def test_unknown_scenario_rejected():
    with pytest.raises(ValueError):
        sim.sim_url("on-fire")


def test_pyserial_url_handler():
    sim.register()
    port = serial.serial_for_url("obdsim://healthy", timeout=1)
    port.write(b"ATI\r")
    assert port.read(port.in_waiting).endswith(b">")
    assert port.read(10) == b""
    port.close()
