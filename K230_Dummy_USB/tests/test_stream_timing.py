"""仅用合成时钟和帧记录验证双相机传输统计。"""

import json

import pytest

from tools.imitation.stream_timing import summarize


START = [(999, 0, 1001)]
END = [(1999, 1000, 2001)]
FRAMES = [(100, 1110, 8, 100), (200, 1210, 9, 210), (300, 1310, 10, 140)]


def test_sample_speed_latency_and_probe_order():
    result = summarize([(950, 10, 1020)] + START, END + [(2000, 1010, 2030)], FRAMES)
    assert result["reliable"]
    assert result["frames"] == 3 and result["duration_s"] == .2
    assert result["fps"] == result["seq_fps"] == 10
    assert result["min_rtt_ms"] == {"before": 2, "after": 2}
    assert result["clock_error_ms"] == pytest.approx(2)
    assert result["interval_ms"]["p50"] == 100
    assert result["latency_ms"] == dict(min=10, p50=10, mean=10, p95=10, max=10)
    assert result["negative_count"] == 0
    assert result["jpeg_bytes"]["p50"] == 140
    json.dumps(result, allow_nan=False)


def test_wrap_between_probes_and_nonzero_drift():
    ref = (1 << 30) - 200
    frames = [((ref + t) % (1 << 30), 1000 + 1.0001*t + 5, i, 600)
              for i, t in enumerate([100, 200, 300])]
    result = summarize([(999, ref, 1001)], [(10999, 9800, 11003)], frames)
    assert result["reliable"]
    assert result["clock_drift_ppm"] == pytest.approx(100)
    assert result["latency_ms"]["p95"] == pytest.approx(5)


def test_missing_samples_and_percentiles_preserve_outliers():
    frames = [(10*i, 1000 + 10*i + i, i + int(i > 7), 10) for i in range(1, 21)]
    result = summarize(START, END, frames)
    assert result["missed_seq"] == 1
    assert result["seq_fps"] > result["fps"]
    assert result["latency_ms"]["p50"] == 10.5
    assert result["latency_ms"]["p95"] == 19
    assert result["latency_ms"]["max"] == 20


@pytest.mark.parametrize("start,end", [
    ([], END), (START, []), (START, [(1999, 10, 2001)]),
    (START + [(1399, 100, 1401)], END),
])
def test_unusable_sync_retains_observed_speed(start, end):
    result = summarize(start, end, FRAMES)
    assert not result["reliable"] and result["warnings"]
    assert result["fps"] == 10
    assert result["latency_ms"] is result["clock_error_ms"] is None


@pytest.mark.parametrize("delay,warning", [(-1, "误差内"), (-5, "超出")])
def test_negative_delay_is_never_clipped(delay, warning):
    frames = [(100, 1100 + delay, 8, 77)] + FRAMES[1:]
    result = summarize(START, END, frames)
    assert not result["reliable"] and result["negative_count"] == 1
    assert result["latency_ms"]["min"] == delay
    assert warning in result["warnings"][0]


def test_asymmetric_and_coarse_sync():
    result = summarize([(980, 0, 1000)], [(1980, 1000, 2000)],
                       [(100, 1100, 1, 2), (200, 1200, 2, 3)])
    assert result["latency_ms"]["p50"] == 10
    assert result["clock_error_ms"] >= 10
    assert not result["reliable"]


def test_invalid_samples_and_incomplete_measurements():
    with pytest.raises(ValueError):
        summarize([(2, 0, 1)], END, FRAMES)
    with pytest.raises(ValueError):
        summarize(START, END, [(0, float("nan"), 1, 10)])
    assert summarize(START, END, [])["fps"] is None
    assert summarize(START, END, FRAMES[:1])["fps"] is None
    assert not summarize(START, END, FRAMES[::-1])["reliable"]
    assert not summarize(START, END, [(210, 1110, 8, 10)] + FRAMES[1:])["reliable"]
    assert not summarize(START, END, [(100, 1110, 10, 10)] + FRAMES[1:])["reliable"]
