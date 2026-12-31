"""短时双相机测试的单路统计，不接触串口、网络或图像。

两次校时各取最短 RTT，按板端时钟在两端之间线性插值。时间戳由板端
打包发送时写入，因此单向延迟只覆盖从打时间戳到 PC 收完一帧的过程。
"""

from __future__ import annotations

import math
import statistics


def _stats(values):
    data = sorted(values)
    if not data:
        return None
    return dict(min=data[0], p50=statistics.median(data), mean=statistics.fmean(data),
                p95=data[math.ceil(.95 * len(data)) - 1], max=data[-1])


def _diff(t, ref):
    # MicroPython ticks_ms() 每 2**30 毫秒回绕。短时采样在半周期以内。
    return (t - ref + (1 << 29)) % (1 << 30) - (1 << 29)


def _anchor(samples):
    if not samples:
        return None
    for start, tick, end in samples:
        if not all(map(math.isfinite, (start, tick, end))) or end < start:
            raise ValueError("校时样本时间无效")
    return min(samples, key=lambda row: row[2] - row[0])


def summarize(before, after, frames) -> dict:
    """统计一次连续采样，所有 PC 时间均为同一 perf_counter 的毫秒数。

    before 和 after 的各行是 (发送前 PC 时间, 板端 ticks_ms, 应答后 PC 时间)。
    frames 按收帧顺序给出 (板端发送 ticks_ms, PC 收齐时间, 接收序号, JPEG 字节数)。
    fps 只计实采样本。序号跳变记录接收端漏采，无法推断板端主动跳过几帧。
    误差界以板端和 PC 时钟在本次测试期间保持线性关系为前提。
    """
    before, after, frames = list(before), list(after), list(frames)
    first, last = _anchor(before), _anchor(after)
    if any(not all(map(math.isfinite, f)) or f[3] < 0 for f in frames):
        raise ValueError("帧样本时间、序号或长度无效")
    gaps = [b[1] - a[1] for a, b in zip(frames, frames[1:])]
    steps = [b[2] - a[2] for a, b in zip(frames, frames[1:])]
    duration = sum(gaps) / 1000
    warnings = []
    out = dict(frames=len(frames), duration_s=duration, fps=None, seq_fps=None,
               missed_seq=sum(max(0, step - 1) for step in steps),
               interval_ms=_stats(gaps), jpeg_bytes=_stats(f[3] for f in frames),
               latency_ms=None, clock_error_ms=None, clock_drift_ppm=None,
               negative_count=None, reliable=False, warnings=warnings,
               min_rtt_ms={"before": first[2] - first[0] if first else None,
                           "after": last[2] - last[0] if last else None})
    if not gaps:
        warnings.append("少于两帧，无法计算帧率")
    elif duration <= 0 or min(gaps) < 0:
        warnings.append("PC 收帧时间没有连续递增")
        return out
    else:
        out["fps"] = len(gaps) / duration
        if min(steps) > 0:
            out["seq_fps"] = sum(steps) / duration
        else:
            warnings.append("接收序号重复或倒退")
    if not first or not last:
        warnings.append("缺少前校时或后校时，无法估计单向延迟")
        return out
    if not frames:
        return out

    s0, ref, e0 = first
    s1, tick1, e1 = last
    span = _diff(tick1, ref)
    ticks = [_diff(f[0], ref) for f in frames]
    if (span <= 1 or e0 > frames[0][1] or frames[-1][1] > s1
            or min(ticks) < 0 or max(ticks) > span
            or any(b <= a for a, b in zip(ticks, ticks[1:]))):
        warnings.append("校时未覆盖全部样本，或板端时钟停滞、倒退")
        return out

    # 每个探针读数 t 对应 [t,t+1) 内的某个瞬间，PC 时间在 [s,e] 内。
    # 对线性时钟 PC = a + b*t，要求所有 s-b*(t+1) <= 所有 e-b*t。
    # 用全部探针检查有无共同可行的时钟，避免最短 RTT 掩盖时钟跳变。
    probes = [(s, _diff(t, ref), e) for s, t, e in before + after]
    low, high = 0., math.inf
    for s, t, _ in probes:
        for _, u, e in probes:
            delta = t + 1 - u
            if delta > 0:
                low = max(low, (s - e) / delta)
            elif delta < 0:
                high = min(high, (s - e) / delta)
            elif s > e:
                high = -1
    if high <= 0 or low > high:
        warnings.append("多次校时结果相互矛盾，无法建立一致的线性时钟")
        return out

    mid0, mid1 = (s0 + e0) / 2, (s1 + e1) / 2
    out["clock_drift_ppm"] = ((mid1 - mid0) / span - 1) * 1e6
    delays, errors = [], []
    for tick, (_, received, _, _) in zip(ticks, frames):
        sent = mid0 + (mid1 - mid0) * tick / span
        # 插值比例随帧时刻增大，随两个校时端点时刻增大而减小。
        # 为板端毫秒量化在两个方向各预留一整 tick，不假设往返对称。
        earliest = s0 + (s1 - s0) * max(0, tick - 1) / span
        latest = e0 + (e1 - e0) * min(span, tick + 1) / span
        delays.append(received - sent)
        errors.append(max(sent - earliest, latest - sent))
    out.update(latency_ms=_stats(delays), clock_error_ms=max(errors),
               negative_count=sum(d < 0 for d in delays))
    if any(d < -err for d, err in zip(delays, errors)):
        warnings.append("存在超出校时误差的负延迟，检查时间基准")
    elif out["negative_count"]:
        warnings.append("存在校时误差内的负延迟，保留原始估计值")
    if out["clock_error_ms"] >= out["latency_ms"]["p50"]:
        warnings.append("校时误差覆盖中位延迟，无法可靠分辨")
    out["reliable"] = not warnings
    return out
