"""stream_bench 的电脑端分析：用已知滞后、已知锁存时刻的合成数据核对判读。"""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "tools"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from tools.servo import stream_bench as sb  # noqa: E402

WRAP = 1 << 32


def test_unwrap_device_across_32bit_wrap():
    raw = [WRAP - 3000, WRAP - 1000, 500, 2500]
    assert sb.unwrap_device(raw).tolist() == [WRAP - 3000, WRAP - 1000, WRAP + 500, WRAP + 2500]


def test_best_lag_recovers_known_delay():
    t = np.arange(0, 4e6, 20000.0)
    ref = np.sin(2 * math.pi * t / 2e6)
    meas = np.sin(2 * math.pi * (t - 37000) / 2e6)
    lag, rms = sb.best_lag(t, meas, t, ref, np.arange(0, 201, 1))
    assert lag == pytest.approx(37, abs=1)
    assert rms < .02                                  # 开头 37 ms 参考没有更早的数据，插值取端点


def _sine_samples(lag_ms, start_raw=WRAP - 1_000_000, amp=2.0, freq=.5, rate=50, cycles=2, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    out = []
    omega = 2 * math.pi * freq
    n = int(cycles / freq * rate)
    for k in range(n):
        t = k / rate
        q = amp * (1 - math.cos(omega * t))
        v = amp * omega * math.sin(omega * t)
        tm = max(0.0, t - lag_ms / 1000.0)
        meas = amp * (1 - math.cos(omega * tm)) + rng.normal(0, noise)
        dev = (start_raw + int(t * 1e6)) % WRAP
        out.append((int(t * 1e6), q, v, dev, meas, 0, 1, 0, 0.1))
    return {"samples": out, "amplitude_deg": amp, "max_rtt_us": 2100, "final_state": "x"}


def test_sine_lag_passes_and_fails_against_the_criterion():
    good = sb.analyze_sine(_sine_samples(25, noise=.002))
    assert good["lag_ms"] == pytest.approx(25, abs=2)
    assert good["exchange_hz"] == pytest.approx(50, abs=1)
    assert all(good["checks"].values())
    slow = sb.analyze_sine(_sine_samples(115))
    assert slow["lag_ms"] == pytest.approx(115, abs=2)
    assert slow["checks"]["lag"] is False


def test_sine_reports_fault_and_too_few_samples():
    raw = _sine_samples(20)
    sample = list(raw["samples"][-1])
    sample[6], sample[7] = 3, 1
    raw["samples"][-1] = tuple(sample)
    out = sb.analyze_sine(raw)
    assert out["halted"] and out["faults"] == [1]
    assert out["checks"]["no_fault"] is False
    assert sb.analyze_sine({"samples": raw["samples"][:5], "amplitude_deg": 2})["checks"] == {"enough_samples": False}


def _watchdog_rows(halt_delay_ms, fault=1, timeout_ms=100, start=WRAP - 200_000):
    rows = []
    t = start
    q = 10.0
    for k in range(20):                       # 5°/s，20 ms 一条
        rows.append(("cmd", k * 20, t % WRAP, q, 1, 0))
        last_t, last_q = t, q
        t += 20000
        q += .1
    t = last_t + 3000
    halt_at = last_t + halt_delay_ms * 1000
    while t < last_t + 700_000:
        halted = t >= halt_at
        joint = last_q + min(.6, (t - last_t) / 1e6 * 5)
        rows.append(("poll", 0, t % WRAP, joint, 3 if halted else 1, fault if halted else 0))
        t += 5000
    return {"q0": [0] * 6, "last_cmd_q": last_q, "last_cmd_dev_us": last_t % WRAP, "rows": rows, "end_state": "x"}


def test_watchdog_timing_and_fault():
    out = sb.analyze_watchdog(_watchdog_rows(102), 100)
    assert out["halted"] and out["fault"] == 1
    assert out["halt_after_last_cmd_ms"] == pytest.approx(102, abs=3)
    assert out["overtravel_deg"] == pytest.approx(.6, abs=1e-6)
    assert all(out["checks"].values())
    late = sb.analyze_watchdog(_watchdog_rows(180), 100)
    assert late["checks"]["timely"] is False
    wrong = sb.analyze_watchdog(_watchdog_rows(100, fault=3), 100)
    assert wrong["checks"]["fault_is_watchdog"] is False


def test_watchdog_never_halted():
    raw = _watchdog_rows(10_000)
    out = sb.analyze_watchdog(raw, 100)
    assert out == {"timeout_ms": 100, "last_cmd_q": raw["last_cmd_q"], "end_state": "x",
                   "halted": False, "checks": {"halted": False}}


def test_reject_checks():
    rows = []
    for k in range(30):
        bad = k == 10
        rows.append((k * 20, bad, bad, 1, 0, 5.0 + (0.01 if k > 20 else 0.0), k * 20000))
    out = sb.analyze_reject({"q0": [5.0] + [0] * 5, "rows": rows})
    assert out["bad_rejected"] and out["rejected_cleared_after"]
    assert all(out["checks"].values())
    moved = [list(r) for r in rows]
    moved[11][5] = 5.4
    out = sb.analyze_reject({"q0": [5.0] + [0] * 5, "rows": [tuple(r) for r in moved]})
    assert out["checks"]["no_motion"] is False
    accepted = [list(r) for r in rows]
    accepted[10][2] = False
    assert sb.analyze_reject({"q0": [5.0] + [0] * 5, "rows": [tuple(r) for r in accepted]})["checks"]["bad_rejected"] \
        is False


def test_camlag_recovers_image_delay():
    rng = np.random.default_rng(1)
    start = WRAP - 500_000
    joints, frames = [], []
    omega = 2 * math.pi * .5
    q = lambda t: 2 * (1 - math.cos(omega * t))       # noqa: E731
    for k in range(int(6 / .04)):
        t = k * .04                                   # 25 Hz：取帧、检测、交换
        t_frame = t - .012                            # 帧取回比交换早 12 ms
        px = 180 + 8.3 * q(t_frame - .048) + rng.normal(0, .4)
        dev = int(start + t * 1e6)
        joints.append((dev % WRAP, q(t)))
        frames.append((dev % WRAP, 12000, px, 120, 40, 900))
    out = sb.analyze_camlag({"joints": joints, "frames": frames})
    assert out["img_lag_ms"] == pytest.approx(48, abs=3)
    assert out["px_per_deg"] == pytest.approx(8.3, rel=.05)
    assert all(out["checks"].values())
    assert sb.analyze_camlag({"joints": joints, "frames": frames[:5]})["checks"] == {"frames": False}


def test_readonly_checks_reply_age_only_when_enabled():
    raw = {"rtt_us": [1800] * 90 + [2900] * 10, "ja_us": [12000] * 10, "age_ms": [255] * 100,
           "dev_us": list(range(0, 100_000, 1000)), "enabled": False, "stats": {}, "desc": "x"}
    out = sb.analyze_readonly(raw)
    assert out["state_rtt_ms"]["p95"] == pytest.approx(2.9, abs=.01)
    assert "reply_age" not in out["checks"] and all(out["checks"].values())
    raw.update(enabled=True)
    assert sb.analyze_readonly(raw)["checks"]["reply_age"] is False
    raw.update(age_ms=[3] * 100)
    assert all(sb.analyze_readonly(raw)["checks"].values())


def test_board_source_compiles_and_compacts():
    from tools.servo import approach_servo as ap
    from tools.servo.feasibility import COMMON

    ns = {}
    exec(COMMON + sb.BENCH, ns)
    for name in ("_sb_readonly", "_sb_motion", "_sb_camlag", "_sb_reject", "_sb_watchdog"):
        assert callable(ns[name])
    compile(ap.compact_source(COMMON + sb.BENCH), "<board>", "exec")


def test_motion_defaults_fit_the_first_test_limits():
    p = sb.MOTION_DEFAULTS
    omega = 2 * math.pi * p["freq"]
    assert p["amp"] * omega <= p["max_vel"] and p["amp"] * omega ** 2 <= p["max_acc"]
    assert p["reject_deg"] > 5.0                       # 固件拒收阈值 5°
    assert p["wd_vel"] <= p["max_vel"]
    c = sb.CAMLAG_DEFAULTS
    omega = 2 * math.pi * c["freq"]
    assert c["amp"] * omega <= c["max_vel"] and c["amp"] * omega ** 2 <= c["max_acc"]


def test_cli_requires_motion_token():
    with pytest.raises(SystemExit):
        sb.main(["motion"])
    with pytest.raises(SystemExit):
        sb.main(["camlag", "--execute", "yes"])
    with pytest.raises(SystemExit):
        sb.main(["readonly", "--timeout-ms", "5"])
