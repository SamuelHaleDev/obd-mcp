import obd
import pytest

from obd_mcp.session import ObdSession

obd.logger.setLevel("ERROR")


def _session(port):
    s = ObdSession()
    s.connect(port)
    return s


@pytest.fixture(scope="module")
def healthy():
    s = _session("sim")
    yield s
    s.disconnect()


@pytest.fixture(scope="module")
def lean():
    s = _session("sim:lean")
    yield s
    s.disconnect()
