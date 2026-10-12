"""打印码角点映射和日志统计的离线可重复检查。"""

from pathlib import Path
import sys

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.solve_cube_corner_order import solve  # noqa: E402
from tools.pose_log_stats import (  # noqa: E402
    compare, repeatability, summarize)


def test_corner_order_uses_same_frame_and_marker_orientation(tmp_path):
    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_APRILTAG_16h5)
    marker = cv2.aruco.generateImageMarker(dictionary, 0, 80)
    frame = np.full((240, 400), 255, dtype=np.uint8)
    frame[80:160, 160:240] = marker
    path = tmp_path / "corner.jpg"
    cv2.imencode(".jpg", frame,
                 [cv2.IMWRITE_JPEG_QUALITY, 100])[1].tofile(path)
    # 模拟 CanMV 从右上角开始的顺时针返回顺序。
    raw = ((239, 80), (239, 159), (160, 159), (160, 80))
    result = solve(path, repr(raw))
    assert result["order"] == (2, 1, 0, 3)
    assert result["max_px"] < 2.0


def test_pose_log_stats_excludes_hold_and_compares_so3(tmp_path, capsys):
    first = tmp_path / "first.log"
    second = tmp_path / "second.log"
    first.write_text(
        "POSE,1,1000,FOUND,0,10,0,300,0,0,0,0.5,2,filt\n"
        "POSE,2,1100,HOLD,-1,10,0,300,0,0,0,,,filt\n"
        "POSE,3,1200,FOUND,0,12,0,300,0,0,0,0.4,2,filt\n",
        encoding="utf-8")
    second.write_text(
        "POSE,1,1000,FOUND,0,61,0,300,0,0,90,0.5,2,filt\n"
        "POSE,2,1100,FOUND,0,61,0,300,0,0,90,0.4,2,filt\n",
        encoding="utf-8")
    a, b = summarize(first), summarize(second)
    assert (a["valid"], a["total"]) == (2, 3)
    assert a["stats"]["X"][0] == 11.0
    assert a["fps"] == 10.0
    compare(a, b)
    output = capsys.readouterr().out
    assert "距离=50.000 mm" in output
    assert "90.000 deg" in output


def test_pose_log_stats_handles_roll_wrap(tmp_path):
    log = tmp_path / "wrap.log"
    log.write_text(
        "POSE,1,1000,FOUND,0,0,0,300,179.9,0,0,0.1,4,filt\n"
        "POSE,2,1100,FOUND,0,0,0,300,-179.9,0,0,0.1,4,filt\n",
        encoding="utf-8")
    mean, stdev, peak_to_peak = summarize(log)["stats"]["Roll"]
    assert abs(abs(mean) - 180.0) < 1e-6
    assert abs(stdev - 0.1) < 1e-6 and abs(peak_to_peak - 0.2) < 1e-6


def test_pose_log_stats_repeatability_splits_on_lost_gaps(tmp_path):
    lines, frame, ticks = [], 0, 0
    for index, x in enumerate((10.0, 11.0, 10.5)):
        for k in range(12):  # 放置段：前 2 s 为手离开/收敛，记 X=50 应被舍弃
            frame += 5
            ticks += 300
            value = 50.0 if k < 6 else x
            lines.append("POSE,%d,%d,FOUND,0,%s,0,300,180,0,%d,0.1,4,filt" %
                         (frame, ticks, value, index))
        for _ in range(4):  # 拿走：LOST
            frame += 5
            ticks += 300
            lines.append("POSE,%d,%d,LOST,-1,,,,,,,,,filt" % (frame, ticks))
    log = tmp_path / "repeat.log"
    log.write_text("\n".join(lines) + "\n", encoding="utf-8")
    result = repeatability(log)
    assert np.allclose(result["positions"][:, 0], (10.0, 11.0, 10.5))
    assert abs(result["std"][0] - np.std((10.0, 11.0, 10.5))) < 1e-9
    assert max(result["angles"]) < 1.01  # Yaw 0/1/2 deg，离均值最大约 1 deg
