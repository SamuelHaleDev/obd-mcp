"""In-process ELM327 + vehicle simulator."""

from __future__ import annotations

import serial

from .vehicle import SCENARIOS, SIM_CALIBRATION_ID, SIM_VIN

URL_SCHEME = "obdsim"

__all__ = ["SCENARIOS", "SIM_CALIBRATION_ID", "SIM_VIN", "URL_SCHEME", "register", "sim_url"]


def register() -> None:
    """Teach pyserial to resolve ``obdsim://`` URLs to the simulator."""
    if __name__ not in serial.protocol_handler_packages:
        serial.protocol_handler_packages.append(__name__)


def sim_url(scenario: str = "healthy") -> str:
    if scenario not in SCENARIOS:
        raise ValueError(f"unknown simulator scenario {scenario!r}; choose from {', '.join(SCENARIOS)}")
    return f"{URL_SCHEME}://{scenario}"
