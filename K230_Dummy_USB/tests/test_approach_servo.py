"""斜向接近闭环的离线测试（真实标定模型 + 仿真相机，不访问硬件）。"""
import json
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.grasp.grasp_planner import GraspPreflightError  # noqa: E402
from tools.servo import approach_servo as ap  # noqa: E402

SEED = ag.BOARD_OBSERVATION_POSES[0]
MID = (129.0, 91.0)
# 10-18 标定偏差离线拟合（both）得到的相机安装修正：当作“真实相机”与模型之差
MOUNT_ERROR = np.array([2.26, 0.655, -0.117, -2.29, 9.5, -3.53])
_PLANS = {}


def plan(xy=MID, yaw=0.0):
    key = (tuple(xy), yaw)
    if key not in _PLANS:
        _PLANS[key] = ap.choose_path(xy, yaw, SEED)
    return _PLANS[key]


class PathTests(unittest.TestCase):
    def test_diagonal_then_horizontal(self):
        pts = ap.path_points()
        self.assertEqual(pts[0], (60.0, 65.0))
        self.assertEqual(pts[-1], (0.0, ap.GRASP_TCP_HEIGHT_MM))
        tail = [h for b, h in pts if b <= 15.0]
        self.assertTrue(all(abs(h - ap.GRASP_TCP_HEIGHT_MM) < 1e-9 for h in tail))
        gaps = [np.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(pts, pts[1:])]
        self.assertLessEqual(max(gaps), ap.STEP_MM + 1e-9)

    def test_feature_uses_top_edge(self):
        np.testing.assert_allclose(ap.feature([100, 50, 140, 240]), [120, 50])

    def test_cube_visible_all_the_way(self):
        steps, start = plan()
        self.assertIsNotNone(steps)
        self.assertEqual(ap.check_visibility(steps), [])
        # 越靠近方块越往画面下方走
        tops = [s["feature"][1] for s in steps]
        self.assertGreater(tops[-1] - tops[0], 80)

    def test_lower_part_may_leave_frame_but_box_is_clipped(self):
        steps, _ = plan()
        self.assertLessEqual(steps[-1]["box"][3], 240)

    def test_returns_none_when_never_visible(self):
        with mock.patch.object(ap, "check_visibility", return_value=[(0, "x")]):
            self.assertEqual(ap.choose_path(MID, 0.0, SEED), (None, None))


class SafetyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profile = ag.require_operator_override_evidence()

    def test_mid_board_plan_passes_including_correction_corners(self):
        steps, _ = plan()
        self.assertEqual(ap.check_plan(steps, self.profile, MID, 0.0, 8.0, start=np.asarray(SEED, float)), [])

    def test_fingers_never_touch_target_at_yaw(self):
        steps, _ = plan(MID, 20.0)
        for path in [[s["q"] for s in steps]] + ap.offset_corner_paths(steps, 8.0):
            self.assertTrue(ap.check_target_clearance(path, self.profile, MID, 20.0)[0])

    def test_target_clearance_detects_cube_in_the_way(self):
        steps, _ = plan()
        # 方块实际沿夹紧方向偏 25 mm（不在两指之间）：一侧手指必然压上去
        xy = np.asarray(MID) + [0, 25]
        ok, hit = ap.check_target_clearance([s["q"] for s in steps], self.profile, xy, 0.0)
        self.assertFalse(ok)
        self.assertIn("finger", hit["component"])

    def test_correction_range_checks_full_axis_offsets(self):
        # 板端按模长限幅：纯接近 / 纯横向能修到整 max_mm，检查必须覆盖（不只是四个斜角）
        steps, _ = plan()
        paths = ap.offset_corner_paths(steps, 10.0)
        self.assertEqual(len(paths), 8)
        jq = np.asarray(steps[-1]["jq"])
        offsets = [np.linalg.lstsq(jq, np.asarray(p[-1]) - steps[-1]["q"], rcond=None)[0] for p in paths]
        for target in ([10, 0], [0, 10], [-10, 0], [0, -10]):
            self.assertTrue(any(np.allclose(o, target, atol=1e-6) for o in offsets), target)
        self.assertTrue(all(abs(np.linalg.norm(o) - 10.0) < 1e-6 for o in offsets))

    def test_checked_path_prefers_deepest_grasp_height(self):
        start = np.asarray(SEED, float)
        steps, _, problems = ap.choose_checked_path(MID, 0.0, SEED, self.profile, 8.0, start=start)
        self.assertEqual(problems, [])
        chosen = steps[-1]["height_mm"]
        self.assertIn(chosen, ap.GRASP_HEIGHTS_MM)
        for h1 in ap.GRASP_HEIGHTS_MM[:ap.GRASP_HEIGHTS_MM.index(chosen)]:    # 更深的每一档都确实没过
            deeper, _ = ap.choose_path(MID, 0.0, SEED, h1=h1)
            self.assertTrue(deeper is None or ap.check_plan(deeper, self.profile, MID, 0.0, 8.0, start=start))

    def test_checked_path_rises_when_deeper_fails(self):
        real = ap.check_plan

        def fake(steps, *args, **kwargs):
            if steps[-1]["height_mm"] < ap.GRASP_HEIGHTS_MM[-1]:
                return ["board_clearance:left_finger"]
            return real(steps, *args, **kwargs)

        with mock.patch.object(ap, "check_plan", side_effect=fake):
            steps, _, problems = ap.choose_checked_path(MID, 0.0, SEED, self.profile, 8.0)
        self.assertEqual(problems, [])
        self.assertEqual(steps[-1]["height_mm"], ap.GRASP_HEIGHTS_MM[-1])
        with mock.patch.object(ap, "check_plan", return_value=["x"]):
            steps, _, problems = ap.choose_checked_path(MID, 0.0, SEED, self.profile, 8.0)
        self.assertEqual(problems, ["x"])

    def test_no_placeholder_keepout_at_board_origin_corner(self):
        # 包络文件里原点角的占位方块已不参与检查（现场原点角是空的）：近原点方块不再被误判扫到
        self.assertEqual(self.profile["cube_bounds_board_mm"], ag.NO_CUBE_BOUNDS_BOARD_MM)
        steps, _ = plan((53.0, 53.0))
        problems = ap.check_plan(steps, self.profile, (53.0, 53.0), 0.0, 8.0)
        self.assertFalse(any("cube_sweep" in p for p in problems), problems)


class SimulationTests(unittest.TestCase):
    def test_accurate_model_with_reference_converges(self):
        r, _, _ = ap.simulate(MID, 0.0, SEED, [3, -2], noise=.3)
        self.assertEqual(r["status"], "converged")
        self.assertLess(np.linalg.norm(r["final_tcp_error_mm"]), .3)

    def test_reference_frame_removes_camera_mount_error(self):
        without, _, _ = ap.simulate(MID, 0.0, SEED, [3, -2], mount_delta=MOUNT_ERROR, reference=False)
        with_ref, _, _ = ap.simulate(MID, 0.0, SEED, [-4, 3], mount_delta=MOUNT_ERROR, reference=True)
        self.assertGreater(np.linalg.norm(without["final_tcp_error_mm"]), 2.0)
        self.assertEqual(with_ref["status"], "converged")
        self.assertLess(np.linalg.norm(with_ref["final_tcp_error_mm"]), .5)

    def test_correction_is_clamped_and_far_target_is_handed_back(self):
        steps, _ = plan()
        r, _, params = ap.simulate(MID, 0.0, SEED, [0, 12], steps=steps, noise=0)
        self.assertEqual(r["status"], "replan")
        for event in r["events"]:
            self.assertLessEqual(np.hypot(*event["off"]), params["max_mm"] + 1e-6)

    def test_lost_target_stops_without_moving_further(self):
        r, steps, params = ap.simulate(MID, 0.0, SEED, [3, -2], lose_after=4)
        self.assertEqual(r["status"], "lost")
        # 丢失后原地重拍：路径点不再前进
        ks = [e["k"] for e in r["events"]]
        self.assertEqual(len(set(ks[4:])), 1)
        self.assertGreaterEqual(r["elapsed_ms"] - r["last_seen_ms"], params["lost_timeout_ms"])


    def test_stop_before_end_never_commands_later_points(self):
        steps, _ = plan()
        params = ap.servo_params(steps, stop_before_end=3)
        io = ap.SimIO(MID, 0.0, [1, 1], noise=0)
        r = ap.board_servo()(params, io)
        self.assertEqual(r["last_step"], len(steps) - 4)
        self.assertEqual(max(entry[0] for entry in r["log"]), len(steps) - 4)
        stop_q = np.asarray(steps[len(steps) - 4]["q"])
        final_iters = io.moves[len(steps) - 3:]
        self.assertTrue(final_iters)
        for q in final_iters:                       # 停点原地迭代，只做小修正
            self.assertLess(np.max(np.abs(np.asarray(q) - stop_q)), 1.0)
        self.assertEqual(r["status"], "converged")

    def test_retreat_walks_back_to_first_point(self):
        steps, _ = plan()
        params = ap.servo_params(steps)
        ns = {}
        exec(ap.ALIGN + ap.BOARD_IO, ns)
        io = ap.SimIO(MID, 0.0, [0, 0])
        off = [1.0, -2.0]
        ns["_ap_retreat"](params, io, off, len(steps) - 1)
        self.assertEqual(len(io.moves), len(steps))
        expect = np.asarray(steps[0]["q"]) + np.asarray(steps[0]["jq"]) @ off
        np.testing.assert_allclose(io.moves[-1], expect, atol=1e-9)


def ramp(t0, t1, dxy):
    """t0～t1 ms 内把方块匀速挪 dxy（纸面 mm），之后停住。"""
    dxy = np.asarray(dxy, float)
    return lambda t: dxy * min(1.0, max(0.0, (t - t0) / float(t1 - t0)))


def segments(events):
    """把逐帧事件压成 (状态, 原因) 序列，便于断言状态转换。"""
    out = []
    for e in events:
        tag = (e["s"], e["why"])
        if not out or out[-1] != tag:
            out.append(tag)
    return out


class StateMachineTests(unittest.TestCase):
    """验收场景 1～6 的离线仿真（虚拟时钟：到位按 5°/s、dwell 250 ms、取帧 35 ms）。"""

    def sim(self, true_offset, **kw):
        steps, _ = plan()
        r, _, params = ap.simulate(MID, 0.0, SEED, true_offset, steps=steps, **kw)
        return r, params

    def assert_track_never_advances(self, events):
        for a, b in zip(events, events[1:]):
            if b["s"] == "TRACK" and a["s"] == "TRACK":
                self.assertLessEqual(b["k"], a["k"], "跟随状态下不能沿接近路径前进")
                self.assertLessEqual(b["off"][0], a["off"][0] + 1e-6, "跟随状态下接近方向只许后退")

    def test_1_static_target_converges_without_tracking(self):
        r, _ = self.sim([3, -2])
        self.assertEqual(r["status"], "converged")
        self.assertLess(np.linalg.norm(r["final_tcp_error_mm"]), .3)
        self.assertNotIn("TRACK", {e["s"] for e in r["events"]})

    def test_2_target_moved_early_pauses_tracks_then_regrasps_latest_position(self):
        r, params = self.sim([2, -1], motion=ramp(2000, 3000, [0, 6]))
        tags = segments(r["events"])
        self.assertIn(("TRACK", "moving"), tags)
        self.assertIn(("APPROACH", "stable"), tags)
        self.assert_track_never_advances(r["events"])
        self.assertEqual(r["status"], "converged")
        # 对准的是挪动之后的位置，不是规划时的旧坐标
        self.assertLess(np.linalg.norm(r["final_tcp_error_mm"]), .5)

    def test_3_continuous_motion_never_closes(self):
        r, _ = self.sim([0, 0], motion=lambda t: np.array([0, 3 * np.sin(t / 900.0)]))
        self.assertIn(r["status"], ("unstable", "replan", "not_converged"))
        self.assert_track_never_advances(r["events"])

    def test_4_resume_needs_continuous_stability_not_one_frame(self):
        r, params = self.sim([1, 1], motion=ramp(7000, 8000, [-3, 4]))
        self.assertEqual(r["status"], "converged")
        events = r["events"]
        start = next(i for i, e in enumerate(events) if e["why"] == "moving")
        stable = next(i for i, e in enumerate(events) if e["why"] == "stable" and i > start)
        self.assertGreaterEqual(stable - start, 2)
        self.assertGreaterEqual(events[stable]["t"] - events[start]["t"], params["stable_ms"])
        # 疑似移动的第一帧就停下：不修正、不前进
        suspect = [i for i, e in enumerate(events) if e["why"] == "suspect"]
        self.assertTrue(suspect)
        for i in suspect:
            self.assertEqual(events[i]["k"], events[i - 1]["k"])
            self.assertEqual(events[i]["off"], events[i - 1]["off"])

    def test_5_moved_during_final_slide_backs_off_then_regrasps(self):
        r, params = self.sim([0, 0], motion=ramp(10500, 11200, [-5, -4]))
        events = r["events"]
        moving = next(e for e in events if e["why"] == "moving")
        self.assertGreaterEqual(moving["k"], params["slide_from"])
        backs = [e for e in events if e["why"] == "backoff"]
        self.assertTrue(backs)
        # 两指已包住方块时方块移动：先沿原路后退，重新对准后才再推进
        self.assertLess(min(e["k"] for e in backs), moving["k"])
        first_back = events.index(backs[0])
        self.assertEqual(events[first_back - 1]["why"], "moving")
        self.assert_track_never_advances(events)
        self.assertEqual(r["status"], "converged")
        self.assertLess(np.linalg.norm(r["final_tcp_error_mm"]), .5)

    def test_6_short_dropout_holds_position_and_continues(self):
        r, params = self.sim([2, 1], lose_window=[(5000, 6200)])
        events = r["events"]
        missing = [e for e in events if e["box"] is None and e["why"] == "miss"]
        self.assertTrue(missing)
        self.assertEqual(len({e["k"] for e in missing}), 1, "丢帧期间不能前进")
        self.assertTrue(all(e["age"] > 0 for e in missing), "丢帧时显示的数据年龄必须增长")
        self.assertEqual(r["status"], "converged")

    def test_6_long_dropout_is_lost(self):
        r, params = self.sim([2, 1], lose_window=[(5000, 9000)])
        self.assertEqual(r["status"], "lost")

    def test_single_frame_jump_needs_confirmation(self):
        # 只有一帧看到的大跳变（误检/反光）不触发重新规划
        r, _ = self.sim([1, 1], motion=lambda t: np.array([0, 20.0]) if 4000 <= t < 4650 else np.zeros(2))
        tags = segments(r["events"])
        self.assertIn(("APPROACH", "jump"), tags)
        self.assertEqual(r["status"], "converged")

    def test_target_moved_out_of_follow_range_hands_back(self):
        r, params = self.sim([0, 0], motion=ramp(4000, 5000, [0, 14]))
        self.assertEqual(r["status"], "replan")
        self.assertLess(r["last_step"], params["slide_from"])

    def test_events_have_monotonic_board_timestamps(self):
        r, _ = self.sim([2, -1], motion=ramp(2000, 3000, [0, 6]))
        ts = [e["t"] for e in r["events"]]
        self.assertEqual(ts, sorted(ts))
        for e in r["events"]:
            self.assertEqual(len(e["q"]), 6)
            self.assertIn(e["why"], ap.REASONS)


class BoardRunTests(unittest.TestCase):
    def test_since_final_uses_one_board_clock(self):
        """_ap_run 的“最后一帧距今”不能把相机初始化时间算进去（否则闭合前新鲜度检查误判过期）。"""
        steps, _ = plan()
        params = dict(ap.servo_params(steps), arm_s=60)
        ns = {}
        exec(ap.ALIGN + ap.BOARD_IO, ns)

        class BoardSim(ap.SimIO):
            def __init__(self, color, speed, camera=True):
                super().__init__(MID, 0.0, [1, 1], noise=0)
                self.clock = 2500.0                      # 构造时相机初始化已用掉 2.5 s
                self.c = mock.Mock()
                self.api = mock.Mock()

            def close(self):
                pass

        ns["_ApIO"] = BoardSim
        res = ns["_ap_run"](params, "RED", 5.0, False)
        self.assertEqual(res["status"], "converged")
        self.assertLess(res["since_final_ms"], 100)
        self.assertGreaterEqual(res["since_final_ms"], 0)


class FakePort:
    def __init__(self, chunks):
        self.chunks = [bytes(c) for c in chunks]

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, n):
        return self.chunks.pop(0) if self.chunks else b""


class StreamTests(unittest.TestCase):
    def test_events_are_parsed_as_they_arrive(self):
        from tools.nn.fast_upload import RawRepl

        line1 = b"APEV {'t': 10, 'k': 0, 's': 'APPROACH', 'why': 'adv', 'v': None}\r\n"
        line2 = b"APEV {'t': 20, 'k': 1, 's': 'TRACK', 'why': 'moving', 'v': 4.2}\r\n"
        chunks = [line1[:20], line1[20:] + line2[:5], line2[5:] + b"noise\r\nAP={'status': 'converged'}\r\n",
                  b"\x04", b"\x04>"]
        repl = RawRepl(FakePort(chunks))
        seen = []
        out = ap._stream_result(repl, 5, seen.append)
        self.assertEqual([e["why"] for e in seen], ["adv", "moving"])
        self.assertIn("pc_time", seen[0])
        self.assertIn("AP={'status': 'converged'}", out)

    def test_bad_event_line_and_callback_errors_do_not_break_result(self):
        from tools.nn.fast_upload import RawRepl

        chunks = [b"APEV {broken\r\nAPEV {'t': 1}\r\nAP={'status': 'lost'}\r\n\x04\x04>"]
        repl = RawRepl(FakePort(chunks))
        out = ap._stream_result(repl, 5, lambda e: 1 / 0)
        self.assertIn("AP={'status': 'lost'}", out)

    def test_board_error_is_raised(self):
        from tools.nn.fast_upload import RawRepl

        repl = RawRepl(FakePort([b"\x04Traceback: boom\x04>"]))
        with self.assertRaisesRegex(RuntimeError, "boom"):
            ap._stream_result(repl, 5, None)


class GateTests(unittest.TestCase):
    def test_requires_motion_token_or_plan_only(self):
        with self.assertRaises(SystemExit):
            ap.main([])

    def test_release_gate_checked_before_serial_port(self):
        with mock.patch.object(ag, "require_no_board_alignment_hold"), \
             mock.patch.object(ag, "require_operator_override_evidence",
                               side_effect=GraspPreflightError("override blocked")), \
             mock.patch("serial.Serial", side_effect=AssertionError("port opened")):
            with self.assertRaisesRegex(GraspPreflightError, "override blocked"):
                ap.main(["--plan-only"])

    def test_board_code_never_touches_gripper(self):
        for code in (ap.ALIGN, ap.BOARD_IO):
            self.assertNotIn("gripper", code)
            self.assertNotIn("set_pulse", code)
        self.assertIn("disarm()", ap.BOARD_IO)

    def test_reference_file_validated(self):
        with tempfile.TemporaryDirectory() as tmp:
            good, bad = pathlib.Path(tmp, "a.json"), pathlib.Path(tmp, "b.json")
            good.write_text(json.dumps({"feature": [200.5, 131.0]}), encoding="utf-8")
            bad.write_text(json.dumps({"feature": [1, 2, 3]}), encoding="utf-8")
            np.testing.assert_allclose(ap.load_reference(good), [200.5, 131.0])
            with self.assertRaises(ValueError):
                ap.load_reference(bad)


class CloseTestTests(unittest.TestCase):
    def setUp(self):
        self.params = {"q": [[0.0] * 6, [1.0] * 6], "jq": [[[0, 0]] * 6, [[0, 0]] * 6], "arm_s": 60}
        self.runner = mock.Mock()
        self.calls = []

    def run_case(self, result, here):
        from tools.servo import capture_reference as cr

        record = {"gripper_commands": 0}
        with mock.patch.object(ag, "_stable_joints", return_value=np.asarray(here, float)), \
             mock.patch.object(cr, "set_gripper", side_effect=lambda r, pulse, *a: self.calls.append(pulse)), \
             mock.patch.object(ap, "_board_call", side_effect=lambda port, call, **kw:
                               self.calls.append(call.split("(")[0]) or {"retreated": True}):
            ap.close_test_at_grasp(None, self.runner, ag, self.params, result, record, 5.0)
        return record

    def test_converged_at_grasp_closes_then_opens_then_retreats(self):
        record = self.run_case({"status": "converged", "offset_mm": [0, 0], "last_step": 1}, [1.0] * 6)
        self.assertEqual(self.calls, [ag.GRASP_PULSE_US, 2000, "_ap_back"])
        self.assertTrue(record["closed"])
        self.assertEqual(record["gripper_commands"], 2)

    def test_not_converged_never_touches_gripper(self):
        record = self.run_case({"status": "not_converged", "offset_mm": [0, 0], "last_step": 1}, [1.0] * 6)
        self.assertEqual(self.calls, ["_ap_back"])
        self.assertFalse(record["closed"])

    def test_arm_not_at_final_point_stops_without_gripper(self):
        with self.assertRaises(GraspPreflightError):
            self.run_case({"status": "converged", "offset_mm": [0, 0], "last_step": 1}, [2.0] * 6)
        self.assertEqual(self.calls, [])

    def test_close_test_requires_full_path_and_reference(self):
        with self.assertRaises(SystemExit):
            ap.main(["--close-test", "--execute", "I_UNDERSTAND_MOTION", "--reference", "x.json"])
        with self.assertRaises(SystemExit):
            ap.main(["--close-test", "--execute", "I_UNDERSTAND_MOTION", "--stop-before-end", "0"])


class ReferenceCaptureTests(unittest.TestCase):
    def test_summary_uses_top_edge_and_median(self):
        from tools.servo import capture_reference as cr

        hits = [(0, 0, 150, 130, 90, 110, 1), None, (0, 0, 152, 131, 90, 109, 1), (0, 0, 151, 140, 90, 100, 1)]
        s = cr.summarize_hits(hits)
        self.assertEqual(s["feature"], [196.0, 131.0])
        self.assertEqual((s["frames"], s["missed"]), (3, 1))
        self.assertIsNone(cr.summarize_hits([None, None]))

    def test_roi_is_clipped_to_frame(self):
        from tools.servo import capture_reference as cr

        self.assertEqual(cr.capture_roi([150, 136, 242, 240]), [104, 84, 184, 156])

    def test_requires_token_and_gate_before_port(self):
        from tools.servo import capture_reference as cr

        with self.assertRaises(SystemExit):
            cr.main([])
        with mock.patch.object(ag, "require_no_board_alignment_hold"), \
             mock.patch.object(ag, "require_operator_override_evidence",
                               side_effect=GraspPreflightError("override blocked")), \
             mock.patch("serial.Serial", side_effect=AssertionError("port opened")):
            with self.assertRaisesRegex(GraspPreflightError, "override blocked"):
                cr.main(["--plan-only"])

    def test_board_capture_code_is_read_only(self):
        from tools.servo import capture_reference as cr
        from tools.servo import snap_frame as sf

        for code in (cr.CAPTURE, sf.SNAP):
            for word in ("move_j", "set_pulse", "arm_motion", "robot_enable", "open("):
                self.assertNotIn(word, code)

    def test_written_reference_loads_into_servo(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp, "reference.json")
            path.write_text(json.dumps({"status": "completed", "feature": [197.5, 133.0]}), encoding="utf-8")
            np.testing.assert_allclose(ap.load_reference(path), [197.5, 133.0])


if __name__ == "__main__":
    unittest.main()
