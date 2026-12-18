"""pyserial URL handler for ``obdsim://<scenario>``.

``serial.serial_for_url("obdsim://lean")`` returns a port object backed by the
in-process ELM327 simulator, once ``obd_mcp.sim`` has been added to
``serial.protocol_handler_packages`` (see ``obd_mcp.sim.register``).
"""

from __future__ import annotations

import serial

from .vehicle import SimElm327, SimVehicle


class Serial(serial.SerialBase):
    """An in-memory serial port with a simulated ELM327 on the other end."""

    def open(self) -> None:
        scenario = str(self.port).split("://", 1)[1].strip("/") or "healthy"
        self.elm = SimElm327(SimVehicle(scenario))
        self._rx = bytearray()  # bytes written by the host, not yet a full line
        self._tx = bytearray()  # bytes waiting for the host to read
        self.is_open = True

    def close(self) -> None:
        self.is_open = False

    def _reconfigure_port(self) -> None:
        pass  # baud rate and friends mean nothing here

    @property
    def in_waiting(self) -> int:
        return len(self._tx)

    def read(self, size: int = 1) -> bytes:
        # An empty buffer behaves like an instant read timeout.
        data = bytes(self._tx[:size])
        del self._tx[:size]
        return data

    def write(self, data: bytes) -> int:
        self._rx.extend(data)
        while b"\r" in self._rx:
            line, _, rest = bytes(self._rx).partition(b"\r")
            self._rx = bytearray(rest)
            self._tx.extend(self.elm.handle(line.decode("latin-1")).encode("latin-1"))
        return len(data)

    def flush(self) -> None:
        pass

    def reset_input_buffer(self) -> None:
        self._tx.clear()

    def reset_output_buffer(self) -> None:
        self._rx.clear()
