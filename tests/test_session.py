"""ObdSession through python-OBD against the simulator."""

import pytest

from obd_mcp.session import ObdError, ObdSession, decode_vin_year, lookup_dtc
from obd_mcp.sim import SIM_CALIBRATION_ID, SIM_VIN


def codes(group):
    return [c["code"] for c in group["codes"]]


def test_connect_reports_protocol(healthy):
    st = healthy.status()
    assert st["connected"] is True
    assert st["protocol"] == {"id": "6", "name": "ISO 15765-4 (CAN 11/500)"}
    assert st["adapter"] == "ELM327 v1.5"
    assert st["battery_voltage"]["unit"] == "V"
    assert st["simulated"] is True


def test_not_connected_is_a_clear_error():
    s = ObdSession()
    assert s.status()["connected"] is False
    with pytest.raises(ObdError, match="Call connect first"):
        s.read_sensors()


@pytest.mark.parametrize(
    "given, expected",
    [
        ("sim", "obdsim://healthy"),
        ("sim:lean", "obdsim://lean"),
        ("wifi", "socket://192.168.0.10:35000"),
        ("wifi:10.0.0.5:23", "socket://10.0.0.5:23"),
        ("192.168.0.10:35000", "socket://192.168.0.10:35000"),
        ("COM5", "COM5"),
        ("socket://1.2.3.4:5", "socket://1.2.3.4:5"),
    ],
)
def test_resolve_port(given, expected):
    assert ObdSession.resolve_port(given) == expected


def test_resolve_port_bad_scenario():
    with pytest.raises(ObdError, match="unknown simulator scenario"):
        ObdSession.resolve_port("sim:nope")


def test_port_from_environment(monkeypatch):
    monkeypatch.setenv("OBD_MCP_PORT", "sim:lean")
    assert ObdSession.resolve_port(None) == "obdsim://lean"


def test_supported_sensors(healthy):
    names = {s["name"] for s in healthy.supported()["sensors"]}
    assert {"RPM", "COOLANT_TEMP", "SHORT_FUEL_TRIM_1", "LONG_FUEL_TRIM_2", "O2_B1S1", "MAF"} <= names
    assert "STATUS" not in names and "PIDS_A" not in names
    assert "INTAKE_PRESSURE" not in names  # this simulated car is MAF-only


def test_default_snapshot(healthy):
    sensors = healthy.read_sensors()["sensors"]
    assert 650 < sensors["RPM"]["value"] < 850 and sensors["RPM"]["unit"] == "rpm"
    assert sensors["COOLANT_TEMP"]["value"] == 91
    assert sensors["COOLANT_TEMP"]["imperial"] == {"value": 195.8, "unit": "degF"}
    assert abs(sensors["LONG_FUEL_TRIM_1"]["value"]) < 5
    assert "INTAKE_PRESSURE" not in sensors  # unsupported ones are left out of the default set


def test_named_sensors(healthy):
    sensors = healthy.read_sensors(["rpm", "INTAKE_PRESSURE", "ELM_VOLTAGE"])["sensors"]
    assert "value" in sensors["RPM"]
    assert sensors["INTAKE_PRESSURE"]["supported"] is False
    assert sensors["ELM_VOLTAGE"]["unit"] == "V"
    with pytest.raises(ObdError, match="Unknown sensor"):
        healthy.read_sensors(["FLUX_CAPACITOR"])


def test_monitor_sensors(healthy):
    out = healthy.monitor_sensors(["RPM", "O2_B1S1", "INTAKE_PRESSURE"], duration_s=1, interval_s=0.25)
    assert out["sample_count"] >= 4
    rpm = out["sensors"]["RPM"]
    assert len(rpm["samples"]) == out["sample_count"]
    assert rpm["min"] <= rpm["mean"] <= rpm["max"]
    assert out["unsupported"] == ["INTAKE_PRESSURE"]
    with pytest.raises(ObdError):
        healthy.monitor_sensors(["RPM"], duration_s=600)


def test_healthy_car_has_no_codes(healthy):
    out = healthy.read_dtcs()
    assert out["mil_on"] is False
    for group in ("stored", "pending", "permanent"):
        assert out[group] == {"responded": True, "codes": []}
    assert healthy.read_freeze_frame()["present"] is False
    assert healthy.read_readiness()["all_monitors_complete"] is True


def test_lean_car_codes(lean):
    out = lean.read_dtcs()
    assert out["mil_on"] is True and out["ecu_reported_dtc_count"] == 2
    assert codes(out["stored"]) == ["P0171", "P0174"]
    assert codes(out["pending"]) == ["P0171", "P0174", "P0300"]  # 3 codes = multi-frame reply
    assert codes(out["permanent"]) == ["P0171"]
    assert out["stored"]["codes"][0]["description"] == "System Too Lean"
    trims = lean.read_sensors(["LONG_FUEL_TRIM_1", "LONG_FUEL_TRIM_2"])["sensors"]
    assert trims["LONG_FUEL_TRIM_1"]["value"] > 15


def test_freeze_frame(lean):
    ff = lean.read_freeze_frame()
    assert ff["present"] is True
    assert ff["trigger_code"]["code"] == "P0171"
    # Values differ from live data, proving the frame byte is handled.
    assert ff["sensors"]["RPM"]["value"] == 2140
    assert ff["sensors"]["SPEED"]["value"] == 72
    assert ff["sensors"]["COOLANT_TEMP"]["value"] == 88
    assert round(ff["sensors"]["LONG_FUEL_TRIM_1"]["value"], 1) == 24.2
    assert "O2_B1S1" not in ff["sensors"]  # not in the stored frame


def test_vehicle_info(lean):
    info = lean.vehicle_info()
    assert info["vin"] == SIM_VIN  # starts with 1, ends with 000: python-OBD's decoder mangles this
    assert info["model_year_from_vin"] == 2007
    assert info["calibration_id"] == SIM_CALIBRATION_ID
    assert info["protocol"]["id"] == "6"


def test_vin_year():
    assert decode_vin_year("1FMYU93107KA00001") == 2007
    assert decode_vin_year("1FMCU0F70AKA00001") == 2010
    assert decode_vin_year("WBAEV33423KL00001") == 2003
    assert decode_vin_year("short") is None


def test_lookup_dtc():
    assert lookup_dtc("p0300")["description"] == "Random/Multiple Cylinder Misfire Detected"
    assert lookup_dtc("P0171")["scope"] == "generic (SAE)"
    assert lookup_dtc("P1131")["scope"] == "manufacturer-specific"
    with pytest.raises(ObdError):
        lookup_dtc("banana")


def test_clear_requires_confirm_then_clears():
    s = ObdSession()
    s.connect("sim:lean")
    try:
        refused = s.clear_dtcs()
        assert refused["cleared"] is False
        assert codes(s.read_dtcs()["stored"]) == ["P0171", "P0174"]  # untouched

        done = s.clear_dtcs(confirm=True)
        assert done["cleared"] is True and done["ecu_acknowledged"] is True
        # What was erased is handed back so it is not lost.
        assert codes(done["before"]["codes"]["stored"]) == ["P0171", "P0174"]
        assert done["before"]["freeze_frame"]["sensors"]["RPM"]["value"] == 2140
        assert done["after"]["mil_on"] is False
        assert codes(done["after"]["permanent"]) == ["P0171"]  # permanent codes survive
        assert s.read_freeze_frame()["present"] is False
        ready = s.read_readiness()
        assert "CATALYST_MONITORING" in ready["incomplete_monitors"]
        assert ready["since_codes_cleared"]["DISTANCE_SINCE_DTC_CLEAR"]["value"] == 0
    finally:
        s.disconnect()


def test_clear_without_connection_sends_nothing():
    s = ObdSession()
    assert s.clear_dtcs()["cleared"] is False
    with pytest.raises(ObdError):
        s.clear_dtcs(confirm=True)


def test_auto_port_ignores_builtin_serial_ports(monkeypatch):
    from obd_mcp import session

    monkeypatch.delenv("OBD_MCP_PORT", raising=False)
    ports = [{"port": "COM1", "kind": "serial"}]
    monkeypatch.setattr(session, "list_adapters", lambda: {"serial_ports": ports})
    with pytest.raises(ObdError, match="No USB or Bluetooth"):
        ObdSession.resolve_port(None)
    ports.append({"port": "COM4", "kind": "usb"})
    assert ObdSession.resolve_port(None) == "COM4"
    ports.append({"port": "COM7", "kind": "bluetooth"})
    with pytest.raises(ObdError, match="COM4, COM7"):
        ObdSession.resolve_port(None)


def test_profiles(healthy):
    from obd_mcp import profiles

    assert profiles.get(None).name == "generic" and profiles.get("BMW").implemented is False
    assert healthy.status()["profile"] == "generic"
    assert "adapter_chip" not in healthy.status()  # the simulated ELM327 is not an STN chip
    s = ObdSession()
    with pytest.raises(ObdError, match="not implemented yet. No port was opened"):
        s.connect("sim", profile="bmw")
    assert s.status()["connected"] is False
    with pytest.raises(ObdError, match="Unknown profile"):
        s.connect("sim", profile="toyota")


def test_baud_order_and_env(monkeypatch):
    from obd.elm327 import ELM327

    assert ELM327._TRY_BAUDS[0] == 115200
    monkeypatch.setenv("OBD_MCP_BAUDRATE", "fast")
    with pytest.raises(ObdError, match="OBD_MCP_BAUDRATE"):
        ObdSession().connect("sim")


def test_macos_ports(monkeypatch):
    from types import SimpleNamespace

    from obd_mcp import session

    def port(device, vid=None, desc="n/a"):
        return SimpleNamespace(device=device, description=desc, manufacturer=None, product=None, hwid="n/a", vid=vid, pid=0x6015)

    fake = [port("/dev/cu.Bluetooth-Incoming-Port"), port("/dev/cu.usbserial-D30ABCDE", vid=0x0403, desc="FT230X Basic UART")]
    monkeypatch.setattr(session.list_ports, "comports", lambda: fake)
    monkeypatch.delenv("OBD_MCP_PORT", raising=False)
    listed = session.list_adapters()["serial_ports"]
    assert [p["port"] for p in listed] == ["/dev/cu.usbserial-D30ABCDE"]
    assert listed[0]["kind"] == "usb" and "FTDI" in listed[0]["hint"]
    assert ObdSession.resolve_port(None) == "/dev/cu.usbserial-D30ABCDE"
