"""验收脚本。仅使用历史时间记录和每个机位的一张本地样帧。"""
import base64
import json
import statistics
import sys
from pathlib import Path

QA = Path(__file__).resolve().parent
ROOT = QA.parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/dummy_driver"))
from dummy_driver.camera_pair import DualCameraPairer

def audit():
    source = ROOT / "K230_Dummy_USB/build"
    timing = json.loads((source / "dual_timing/20261227-064403-both.json").read_text(encoding="utf8"))["raw"]
    payload = {}
    events = []
    for side in ("top", "wrist"):
        name = "cam_"+side
        img = source / "camera_snapshots/20261229_004610" / (name+".jpg")
        payload[name] = base64.b64encode(img.read_bytes()).decode()
        for _,t,seq,_ in timing[side]["frames"]:
            events.append(dict(name=name,seq=seq,received_ns=round(t*1e6)))
    events.sort(key=lambda r:r["received_ns"])
    pairer = DualCameraPairer(max_skew_ms=30.)
    pairs = []
    for event in events:
        pairs += pairer.push_dict(dict(**event,jpeg_b64=payload[event["name"]]))
    pairs += pairer.flush()
    for side in payload:
        ids = [getattr(p,side).seq for p in pairs]
        assert ids==sorted(set(ids))
    values = sorted(p.skew_ms for p in pairs)
    assert len(events)==1573 and len(pairs)==519 and max(values)<=30
    assert all(p.hardware_synced is False for p in pairs)
    assert all(p.skew_ns==abs(p.cam_top.received_ns-p.cam_wrist.received_ns) for p in pairs)
    print("pairing",len(pairs),"median / P95 / max (ms)",statistics.median(values),values[int(.95*len(values))],max(values))
    replay = json.loads((QA/"independent.json").read_text(encoding="utf8"))
    for name, frames in replay["frames"].items():
        original = [r["received_ns"] for r in events[:180] if r["name"]==name]
        assert len(frames)==len(original) and all(r[3] for r in frames)
        assert len({r[1]-t for r,t in zip(frames,original)})==1
    assert len(replay["pairs"])==58
    for msg in replay["pairs"]:
        assert msg["replay"] and not msg["hardware_synced"]
        assert msg["ros_skew_ns"]==msg["skew_ns"]<=30_000_000
        assert (msg["ros_stamp_top_ns"]-msg["ros_stamp_wrist_ns"]==
                msg["cam_top"]["received_ns"]-msg["cam_wrist"]["received_ns"])
    print("subscriber timestamps and sample JPEGs verified")
    if "--fixture" in sys.argv:
        with (QA/"video_verify.jsonl").open("x",encoding="utf8") as f:
            for event in events[:180]:
                f.write(json.dumps(dict(**event,jpeg_b64=payload[event["name"]]))+"\n")

if __name__=="__main__":
    audit()
