"""Connection profiles: which adapter and which diagnostic language to use.

A profile pairs an adapter type with a protocol stack. ``generic`` is the
legally mandated OBD-II services through an ELM327-compatible adapter and
works on any 1996+ US car. Manufacturer profiles speak the maker's own
diagnostic protocol through the maker's own cable and can reach modules and
data that generic OBD-II never exposes.

Only ``generic`` is implemented. ``bmw`` is declared so the tool surface
(``connect(profile=...)``, ``list_profiles``) is stable before the backend
exists; selecting it opens no port and sends nothing.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field


@dataclass(frozen=True)
class Profile:
    name: str
    title: str
    implemented: bool
    adapter: str
    covers: str
    capabilities: list[str] = field(default_factory=list)
    not_available: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)

    def describe(self) -> dict:
        return asdict(self)


GENERIC = Profile(
    name="generic",
    title="Generic OBD-II (SAE J1979)",
    implemented=True,
    adapter="ELM327-compatible adapter on a serial port or Wi-Fi socket (e.g. Vgate vLinker FS USB, OBDLink, ELM327 clones).",
    covers="Engine / emissions computer of any OBD-II vehicle, whatever the make.",
    capabilities=[
        "live sensor data (mode 01)",
        "freeze frame (mode 02)",
        "stored, pending and permanent trouble codes (modes 03, 07, 0A)",
        "clear codes (mode 04, confirm required)",
        "readiness monitors",
        "VIN and calibration ID (mode 09)",
    ],
    not_available=[
        "modules other than the powertrain computer (ABS, airbag, body, cluster, transmission-specific data)",
        "manufacturer-specific codes' full detail and enhanced PIDs (e.g. Ford mode 22)",
        "Ford MS-CAN modules, even though the vLinker FS hardware can reach that bus",
    ],
)

BMW = Profile(
    name="bmw",
    title="BMW native diagnostics over K-line (K+DCAN cable)",
    implemented=False,
    adapter="BMW K+DCAN USB cable. This is a plain USB-serial level shifter, not an ELM327: "
    "it has no command interpreter, so the generic profile cannot use it.",
    covers="Individual BMW control modules (DME, transmission, ABS/DSC, airbag, cluster, body) on "
    "E-series cars, addressed one by one.",
    capabilities=[],
    not_available=["everything: this profile is a declared placeholder in v0.1"],
    notes=[
        "Planned first step: read-only module identification and fault memory, spoken directly "
        "on the K-line. Coding, adaptation resets and actuator tests stay out until read-only "
        "access is proven, and will require an explicit confirm argument like clear_trouble_codes.",
        "For generic engine codes and live data on a BMW, use the generic profile with an "
        "ELM327-compatible adapter instead; the K+DCAN cable is not needed for that.",
    ],
)

PROFILES: dict[str, Profile] = {p.name: p for p in (GENERIC, BMW)}


def get(name: str | None) -> Profile:
    key = (name or "generic").strip().lower()
    if key not in PROFILES:
        raise KeyError(key)
    return PROFILES[key]
