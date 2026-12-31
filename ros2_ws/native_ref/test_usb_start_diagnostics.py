"""Make sure live observer failure metadata never copies raw board logs or image data."""
import io
import json
from types import SimpleNamespace

import pytest

import live_feed as live
import test_live_usb as usb


@pytest.mark.parametrize("error,expected", [
    ({"camera":"cam_top", "stage":"sensor_run", "raw":"secret"}, {"camera":"cam_top","stage":"sensor_run"}),
    ({"camera":"cam_wrist","stage":"soft_refresh?secret"},None),
    ({"camera":"dual","stage":"resolve_ports"}, {"camera":"dual","stage":"resolve_ports"}),
    ({"camera":"cam_top","stage":"unknown"}, {"camera":"cam_top","stage":"unknown"}),
    ({"camera":"COM1234","stage":"sync"},None),
    (None,None),
])
def test_start_failure_is_filtered_and_keeps_original_error(error,expected):
    clk=usb.FakeClock()
    arm=usb.FakeArmDevice([usb.FakeSnapshot()])
    hub=usb.FakeDualUsbHubNoKwargStop([],[], start_error=RuntimeError("secret"))
    if error is not None:hub.startup_failure=error
    data,err=io.StringIO(),io.StringIO()
    stats=live.run_live_feed(seconds=.2,wrist_transport="usb",
        deps=live.HardwareDeps(usb._make_dual_ports,lambda:hub,lambda:arm),
        stdout=data,stderr=err,clock_ns=clk.clock_ns,sleep_fn=clk.sleep)
    assert stats.error=="camera_start_failed"
    assert not data.getvalue() and "secret" not in err.getvalue() and "COM1234" not in err.getvalue()
    assert json.loads(err.getvalue())["diagnostics"].get("startup_failure")==expected
    assert hub.stopped==1 and arm.exited==1


def test_failure_property_exception_does_not_mask_root_problem():
    class Broken:
        @property
        def startup_failure(self):raise OSError("secret")
    assert live._safe_startup_failure(Broken()) is None
