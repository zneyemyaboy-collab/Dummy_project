"""Receiver smoke checks in the isolated guest test domain, using in-memory data."""
from io import BytesIO, StringIO
import os
from pathlib import Path
import time
import rclpy
from dummy_driver.camera_live import CameraLiveNode
from dummy_driver import live_wire as w

assert os.environ["ROS_LOCALHOST_ONLY"] == "1" and os.environ["ROS_DOMAIN_ID"] == "79"
base = 4_000_000_000
jpg=b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\xff\xd9"
def block(name,t):
    return w.encode_block(dict(name=name,seq=1,sent_ns=base+t,received_ns=base+t+1_000_000),jpg)

def run(fmt, source, corrupt=False):
    node = CameraLiveNode()
    try:
        assert node._wire_format==fmt
        try:
            node.run_stdin(source)
            assert not corrupt, "invalid stream unexpectedly successful"
        except ValueError as e:
            assert corrupt and "incomplete or invalid" in str(e), e
        return node._pairs_sent, node._stale_pairs
    finally:
        node.destroy_node()

def init(fmt):
    rclpy.init(args=["--ros-args","-p","startup_delay_sec:=0.0","-p","wire_format:="+fmt])

init("binary")
try:
    assert run("binary",BytesIO(w.END)) == (0,0)
    run("binary",BytesIO(b"DOB1"),corrupt=True)
    run("binary",BytesIO(w.END+b"x"),corrupt=True)
    run("binary",BytesIO(w.encode_block({"name":"joints","received_ns":base})),corrupt=True)
    # No joint rows. Tail must still flush and be flagged as uninterpolated.
    raw = block("cam_top",0)+block("cam_wrist",2_000_000)
    assert run("binary",BytesIO(raw+w.END)) == (1,0)
    class DelayedEnd(BytesIO):
        def read(self,n=-1):
            if self.tell()==len(raw):
                time.sleep(0.45)
            return super().read(n)
    assert run("binary",DelayedEnd(raw+w.END)) == (0,1)
finally:
    rclpy.shutdown()
init("json")
try:
    assert run("json",StringIO("\n")) == (0,0)
finally:
    rclpy.shutdown()
print("PASS 7 isolated ROS receiver checks: both modes, empty, truncated, trailing, unsealed, tail, stale.")
