"""Replay timestamps only. No device or ROS 2 access and no stored pixels."""
import json, math, sys, base64
from pathlib import Path
BASE = Path(__file__).resolve().parent
sys.path.insert(0,str(BASE.parent/'src'/'dummy_driver'))
from dummy_driver.fusion import CameraJointFuser


def p95(values):
    return round(sorted(values)[math.ceil(len(values)*.95)-1], 3)


def trial(rows, window):
    fuser = CameraJointFuser(pair_basis="sent", early_skew_ms=window)
    out = {}
    early = 0
    waits = []
    for row in rows:
        rec = {k:v for k,v in row.items() if k not in ('size','luma','delivered_ns')}
        if rec['name'] != 'joints':
            rec['jpeg_b64'] = base64.b64encode(b'\xff\xd8\xff\xe0\x00\x10JFIF\x00\xff\xd9').decode()
        result = fuser.push_dict(rec)
        assert not result.rejected_reason, result.rejected_reason
        batch = result.fused_pairs
        if row is rows[-1]:
            batch += fuser.flush()
        for fused in batch:
            p = fused.pair
            assert not fused.execution_allowed and p.skew_ns <= p.max_skew_ns
            key = (p.cam_top.seq, p.cam_wrist.seq)
            assert key not in out
            out[key] = (fused.q_deg, fused.reason, p.send_skew_ms)
            early += int(p.committed_early)
            waits.append((row['delivered_ns']-fused.mid_ns)/1e6)
    for i in (0,1):
        assert len(set(k[i] for k in out)) == len(out)
    return out, dict(pairs=len(out), early=early, interpolated=sum(v[0] is not None for v in out.values()),
                     sent_skew_p95_ms=p95([v[2] for v in out.values()]), replay_wait_p95_ms=p95(waits))


def compare(rows, window=14):
    exact, a = trial(rows, 0)
    fast, b = trial(rows, window)
    return dict(exact=a, fast=b, only_exact=len(exact.keys()-fast.keys()),
                only_fast=len(fast.keys()-exact.keys()), different_for_shared_pairs=sum(
                    exact[k]!=fast[k] for k in exact.keys() & fast.keys()))


if __name__ == '__main__':
    data = {}
    for name in ('first','second'):
        path = BASE.parent/'dualcdc_1230'/'restart_1231'/(name+'.json')
        if path.is_file():
            data[name] = compare(json.loads(path.read_text(encoding='utf-8'))['records'])
    assert data
    (BASE/'replay.json').write_text(json.dumps(data, indent=2), encoding='utf-8')
    print(data)
