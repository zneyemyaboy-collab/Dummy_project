"""模式 A 直接跟踪抓取（10-24 用户设想：板端跟踪一路收到夹取位、原地闭合）离线测试。

仿真用 10-24 现场摆放的纸面位姿与蓝块跟踪参考帧（tests/fixtures/servo_direct_20261024，拍参考帧时就是这次摆放），
不随现场重标定变化；其余测试仍固定 10-05 摆放（conftest）。"""
import json
import pathlib
import sys
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.grasp.grasp_planner import load_board_transform  # noqa: E402
from tools.servo import servo_modes as sm  # noqa: E402
from tools.servo import track_servo as ts  # noqa: E402

FIXTURE = ROOT / "tests" / "fixtures" / "servo_direct_20261024"
BOARD = load_board_transform(FIXTURE / "board_in_base_vision_active.json")
REF = json.loads((FIXTURE / "track_servo_reference_BLUE.json").read_text(encoding="utf-8"))
START = [0.0, -35.0, 155.0, 2.742609, 5.0, 0.0]          # 10-24 摆放的主观察位
_RUNS = {}


def cell_center(cell):
    xy = (15 + 38 * (cell % 5), 15 + 38 * (cell // 5))
    return xy, (BOARD @ np.array([xy[0], xy[1], -12.5, 1.0]))[:3]


def run(cell, yaw=0.0, **extra):
    key = (cell, yaw, tuple(sorted(extra.items())))
    if key not in _RUNS:
        overrides = dict(sm.TrackSettings().board_overrides(sm.MODE_GRASP))
        overrides.update(stream_max_vel=8.0, **extra)
        overrides.pop("stream_ff"), overrides.pop("img_lag_ms")       # 仿真按默认时序
        xy, center = cell_center(cell)
        res, io, _ = ts.simulate(START, lambda t: (center, yaw), board=BOARD, profile=ts.sim_profile(),
                                 reference_box=list(REF["box"]) + [None], reference_j5=REF["joints"][4],
                                 reference_joints=REF["joints"], **overrides)
        grip = np.linalg.inv(BOARD) @ (np.asarray(forward_kinematics(list(io.q))["T_base_tcp"], float) @
                                       np.r_[ts.TOOL, 1.0])
        _RUNS[key] = (res, io, xy, grip)
    return _RUNS[key]


class DirectTrackingSimTests(unittest.TestCase):
    def test_converges_onto_the_cube_at_grasp_height_across_the_paper(self):
        for cell in (2, 12, 18, 22):
            res, io, xy, grip = run(cell)
            with self.subTest(cell=cell):
                self.assertEqual(res["status"], "centered")
                self.assertLess(res["centered_ms"], 20000)
                self.assertAlmostEqual(-grip[2], 28.0, delta=3.0)                     # 参考帧的夹取高度
                self.assertLess(np.hypot(grip[0] - xy[0], grip[1] - xy[1]), 6.0)
                self.assertEqual(sum(1 for e in io.shown if e["why"] == "limit"), 0)

    def test_rotated_cube_still_lands_at_grasp_height(self):
        res, io, xy, grip = run(13, yaw=20.0)
        self.assertEqual(res["status"], "centered")
        self.assertAlmostEqual(-grip[2], 28.0, delta=3.0)

    def test_axial_limit_keeps_a_far_cube_in_view(self):
        res, *_ = run(6, max_axial_mm=None)        # 不限幅：臂直冲向前，方块从画面下沿出去
        self.assertNotEqual(res["status"], "centered")
        res, *_ = run(6)
        self.assertEqual(res["status"], "centered")

    def test_never_closes_in_with_a_large_error_near_the_cube(self):
        _, io, _, _ = run(12)
        near = [e for e in io.shown if e["s"] == "CLOSE" and e["d"] <= 30.0 and e.get("e")]
        self.assertTrue(near)
        self.assertTrue(all(abs(e["e"][0]) < 20 for e in near))

    def test_plane_depth_needs_the_reference_joints(self):
        with self.assertRaises(ValueError):
            ts.track_params(START, list(REF["box"]) + [None], board=BOARD, profile=ts.sim_profile(), plane_mm=12.5)


class _Runner(ag.GraspRunner):
    """direct_grasp 的外部调用全部替身：记录 move / 夹爪指令，不访问串口。"""

    def __init__(self):
        ag.GraspRunner.__init__(self, object(), emit=lambda *a, **k: None)
        self.moves, self.grips, self.joints = [], [], np.asarray(START, float)

    def value(self, expression, timeout=20):
        if "set_pulse_us" in expression:
            pulse = int(expression.split("set_pulse_us(")[1].split(")")[0])
            self.grips.append(pulse)
            return {"last_cli_pulse_us": pulse, "pwm_active": True}
        if "protocol.profile" in expression:
            return "stream"
        return None

    def move(self, goal, speed, label, **kwargs):
        self.moves.append(label)
        self.joints = np.asarray(goal, float)

    def arm(self):
        pass

    def lock(self):
        pass

    def start_vision(self, color, check_files=True):
        pass

    def stop_vision(self):
        pass

    def camera_lend_supported(self):
        self.lend_checked = True
        return True


class MoveToStartTests(unittest.TestCase):
    """伺服切换提速（11-05）：模式 A 到位后不再另读三次关节确认静止。"""

    class Runner:
        def __init__(self):
            self.log = mock.Mock()

        def arm(self):
            pass

        def lock(self):
            pass

        def value(self, expression, timeout=20):
            return True

        def move(self, goal, speed, label, **kwargs):
            return np.asarray(goal, float) + .01        # 到位判定那次读数

    def _start(self, **kwargs):
        reads = []

        def stable(port):
            reads.append(port)
            return np.asarray(ag.RESTING_JOINTS_DEG, float)

        with mock.patch.object(ag, "_stable_joints", stable), \
                mock.patch.object(ag, "_board_clear_path", lambda *a: 99.0):
            out = sm.move_to_start(self.Runner(), "port", START, {}, BOARD, **kwargs)
        return out, len(reads)

    def test_no_settle_returns_the_arrival_reading(self):
        out, reads = self._start(settle=False)
        self.assertEqual(reads, 1)                                   # 只有出发前那次
        np.testing.assert_allclose(out, np.asarray(START) + .01)

    def test_default_still_waits_for_a_still_arm(self):
        _, reads = self._start()
        self.assertEqual(reads, 2)


class DirectGraspFlowTests(unittest.TestCase):
    GRASP_Q = [-1.5, 31.4, 111.0, 2.742609, 4.6, 0.0]

    def _run(self, status="centered", grasp_q=None, source=None, place=(0.0, -40.0, 140.0, 0.0, 30.0, 0.0),
             box=None, held=None):
        runner = _Runner()
        grasp_q = np.asarray(grasp_q or self.GRASP_Q, float)
        calls = {"returned": 0, "held_calls": [], "source_checks": 0}

        def fake_tracking(port, p, color, speed, on_event=None, emit=print):
            on_event({"t": 100, "s": "CLOSE", "why": "closing", "v": 20, "box": box})
            runner.joints = grasp_q
            return {"status": status, "why": status, "centered_ms": 9000, "locked_ms": 0}

        def fake_return(*args):
            calls["returned"] += 1
            return [], []

        def stable(port):
            return np.asarray(runner.joints, float)

        def fake_board_call(port, call, timeout_s, on_event=None, params=None):
            calls["held_calls"].append(call)
            return held

        def fake_source(self, *a):
            calls["source_checks"] += 1
            return source or {"state": "absent", "reason": "测试"}

        def fake_start(*a, **k):
            calls["start_kwargs"] = k
            calls["lend_checked_before_move"] = getattr(runner, "lend_checked", False)
            return np.asarray(START)

        board_json = json.dumps({"T_base_board": BOARD.tolist()})
        with mock.patch.object(sm, "move_to_start", fake_start), \
                mock.patch.object(ts, "session_params", lambda *a, **k: ({"duration_s": 60}, {}, [])), \
                mock.patch.object(ts, "run_board_tracking", fake_tracking), \
                mock.patch.object(ts, "return_to_start", fake_return), \
                mock.patch.object(ag, "_stable_joints", stable), \
                mock.patch.object(ag, "_lift_check", lambda *a: None), \
                mock.patch.object(ag, "_validate_swept_path", lambda *a: None), \
                mock.patch.object(ag, "GRIP_CLOSE_SETTLE_S", 0.0), mock.patch.object(ag, "GRIP_OPEN_SETTLE_S", 0.0), \
                mock.patch.object(ag.Path, "read_text", lambda self, encoding=None: board_json), \
                mock.patch.object(ag.GraspRunner, "_direct_source_check", fake_source), \
                mock.patch.object(ts, "_board_call", fake_board_call), \
                mock.patch.object(ag, "RESTING_JOINTS_DEG", np.asarray(place, float) * 0 + START):
            try:
                return runner.direct_grasp("BLUE", {}, None if place is None else list(place)), runner, calls
            except BaseException as error:
                return error, runner, calls

    def test_converged_pose_is_closed_on_lifted_verified_carried_and_released(self):
        result, runner, calls = self._run()
        self.assertEqual(result["result"], "placed_released_vision_stopped_resting", result)
        self.assertEqual(runner.grips, [ag.GRASP_PULSE_US, 2000])           # 原地闭合，放置位松爪
        self.assertEqual(runner.moves[0], "伺服抓取后垂直抬升")
        self.assertIn("带物搬运到 MoveJ 放置位", runner.moves)
        self.assertAlmostEqual(result["grasp_center_board_mm"][2], -28.0, delta=6.0)
        self.assertEqual(calls["returned"], 0)
        # 到位后直接开始跟踪：不另读三次关节，借相机能力在展开前就查好
        self.assertIs(calls["start_kwargs"].get("settle"), False)
        self.assertTrue(calls["lend_checked_before_move"])

    def test_not_centered_returns_without_closing(self):
        result, runner, calls = self._run(status="lost")
        self.assertIsInstance(result, ag.GraspPreflightError)
        self.assertEqual(runner.grips, [])
        self.assertEqual(calls["returned"], 1)

    def test_operator_stop_keeps_the_arm_in_place(self):
        result, runner, calls = self._run(status="stopped")
        self.assertIsInstance(result, KeyboardInterrupt)
        self.assertEqual((runner.grips, calls["returned"]), ([], 0))

    def test_converged_too_high_is_not_closed(self):
        result, runner, calls = self._run(grasp_q=START)              # 主观察位：夹爪中心离纸一百多毫米
        self.assertIsInstance(result, ag.GraspPreflightError)
        self.assertIn("不像夹取位", str(result))
        self.assertEqual(runner.grips, [])

    def test_cube_still_at_source_stops_before_carrying(self):
        result, runner, _ = self._run(source={"state": "present", "reason": "原位仍有同色方块"})
        self.assertEqual(result["result"], "grasp_failed_source_still_occupied")
        self.assertEqual(runner.grips, [ag.GRASP_PULSE_US])               # 闭合后不再松开、不搬运
        self.assertNotIn("带物搬运到 MoveJ 放置位", runner.moves)

    # ---- 抓取后提速（10-24）：抬升后就地看夹爪里的方块 ----
    BOX = [137, 122, 100, 112]          # 实机收敛框（grasp_a2ad0a42… 最后几帧）

    def test_held_cube_is_carried_straight_from_the_lift_pose(self):
        held = [None, None] + [[138, 123, 99, 110]] * 4 + [None]
        result, runner, calls = self._run(box=self.BOX, held=held)
        self.assertEqual(result["result"], "placed_released_vision_stopped_resting", result)
        self.assertEqual(result["held_check"]["state"], "held")
        self.assertEqual(result["grasp_verification"]["method"], "in_gripper")
        self.assertEqual(calls["held_calls"], ["_tk_held('BLUE', %d)" % ag.DIRECT_HELD_FRAMES])
        self.assertEqual(calls["source_checks"], 0)
        self.assertEqual(runner.moves, ["伺服抓取后垂直抬升", "带物搬运到 MoveJ 放置位", "松爪后返回 resting"])

    def test_cube_left_on_the_table_falls_back_to_the_source_check(self):
        # 没夹住：方块留在桌上，抬升后框缩到一半、下移
        held = [None, None] + [[160, 190, 52, 48]] * 5
        result, runner, calls = self._run(box=self.BOX, held=held,
                                          source={"state": "present", "reason": "原位仍有同色方块"})
        self.assertEqual(result["held_check"]["state"], "unknown")
        self.assertEqual(calls["source_checks"], 1)
        self.assertIn("抬升后回主观察位复查", runner.moves)
        self.assertEqual(result["result"], "grasp_failed_source_still_occupied")
        self.assertNotIn("带物搬运到 MoveJ 放置位", runner.moves)

    def test_released_camera_falls_back_to_the_source_check(self):
        result, runner, calls = self._run(box=self.BOX, held=None)
        self.assertEqual(result["held_check"]["reason"], "跟踪相机已释放")
        self.assertEqual(calls["source_checks"], 1)
        self.assertEqual(result["result"], "placed_released_vision_stopped_resting")

    def test_held_box_match_rules(self):
        box0 = self.BOX
        self.assertTrue(ag.held_box_matches(box0, [140, 118, 108, 115]))
        self.assertFalse(ag.held_box_matches(box0, [160, 190, 52, 48]))     # 留在桌上：小、下移
        self.assertFalse(ag.held_box_matches(box0, [170, 122, 100, 112]))    # 横向偏 33 px
        self.assertFalse(ag.held_box_matches(box0, None))

    def test_board_held_check_reads_the_held_camera(self):
        ns = ts.board_namespace()

        class Sensor:
            def snapshot(self, chn=None, timeout=None):
                return "img"
        hits = iter([None, (0, 0, 137, 122, 100, 112, 900), (0, 0, 138, 123, 99, 110, 880)])
        ns["_vs_blob"] = lambda img, color, roi: next(hits)
        ns["_HUD"] = {"s": Sensor(), "hud": None, "lent": True}
        with mock.patch.dict(sys.modules, {"media": mock.MagicMock(), "media.sensor": mock.MagicMock()}):
            self.assertEqual(ns["_tk_held"]("BLUE", 3), [None, [137, 122, 100, 112], [138, 123, 99, 110]])
            ns["_HUD"] = None
            self.assertIsNone(ns["_tk_held"]("BLUE", 3))

    def test_run_routes_servo_acquire_only_in_execute_mode(self):
        with mock.patch.object(ag, "require_no_board_alignment_hold"), \
                mock.patch("serial.Serial", side_effect=AssertionError("不应打开串口")):
            with self.assertRaises(ValueError):
                ag.run("COM_NONE", "BLUE", acquire="servo")


if __name__ == "__main__":
    unittest.main()
