"""视觉伺服跟踪（tools/servo/track_servo.py）离线测试：真实标定模型 + 仿真相机与关节动态，不访问硬件。"""
import math
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.servo import servo_hud  # noqa: E402
from tools.servo import track_servo as ts  # noqa: E402
from tools.servo.calibration_bias_fit import camera_transform  # noqa: E402

# 测试固定读 10-05 摆放的纸面（conftest）：起点用那次摆放的主观察位，纸面范围 / 离纸高度检查与之一致
Q0 = list(ag.DEFAULT_BOARD_OBSERVATION_POSES[0])
# 10-05 摆放下这个观察位的夹爪中心在纸面 x ≈ −38 mm（纸在更远处）：纸面盒按那次摆放放宽，范围检查另有专门用例
BOX = {"paper_box_mm": [-120.0, -60.0, 215.0, 250.0]}
# 10-18 标定偏差离线拟合得到的相机安装修正：当作“真实相机”与模型之差（同 test_approach_servo）
MOUNT_ERROR = np.array([2.26, 0.655, -0.117, -2.29, 9.5, -3.53])
_CACHE = {}


def _r5(q):
    return np.asarray(forward_kinematics(q)["T_base_wrist_before_j6"], float)[:3, :3]


def offset5():
    if "off5" not in _CACHE:
        _CACHE["off5"] = ts.reference_offset()
    return _CACHE["off5"]


def ahead(mm, dy=0.0, dz=0.0, dx=0.0):
    """起点夹爪前方 mm（沿接近方向、按参考关系）再在底座系平移 (dx, dy, dz) 的方块中心。"""
    return ts.grip_center(Q0) + _r5(Q0) @ (offset5() + [0, 0, mm]) + np.array([dx, dy, dz])


def run(key, cube, *, mount=None, area=True, **params):
    if key not in _CACHE:
        rb = list(ts.sim_reference_box(Q0, offset5(), mount_delta=mount))
        if not area:
            rb[4] = None
        _CACHE[key] = ts.simulate(Q0, cube, mount_delta=mount, reference_box=rb, **dict(BOX, **params))
    return _CACHE[key]


def final_error(io, center):
    return float(np.linalg.norm(ts.grasp_error_mm(io.q, center, offset5())))


class GeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ns = ts.board_namespace()
        cls.p = ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile(), **BOX)

    def test_board_fk_matches_host_fk(self):
        rng = np.random.default_rng(1)
        for _ in range(20):
            q = list(Q0 + rng.uniform(-30, 30, 6))
            r5, flange, _ = self.ns["_tk_fk"](q)
            fk = forward_kinematics(q)
            np.testing.assert_allclose(flange, fk["position_mm"], atol=1e-9)
            np.testing.assert_allclose(r5, np.asarray(fk["T_base_wrist_before_j6"])[:3, :3], atol=1e-12)

    def test_board_camera_matches_calibration_model_at_fixed_wrist(self):
        rng = np.random.default_rng(2)
        model = ts.ap._model()
        for _ in range(10):
            q = list(Q0)
            q[:3] = list(np.asarray(Q0[:3]) + rng.uniform(-20, 20, 3))
            rc, oc = self.ns["_tk_cam"](self.p, q)[:2]
            T = camera_transform(np.asarray(q), model)
            np.testing.assert_allclose(rc, T[:3, :3], atol=1e-9)
            np.testing.assert_allclose(oc, T[:3, 3], atol=1e-6)

    def test_board_camera_follows_the_calibration_model_as_the_wrist_moves(self):
        # 放开 J5 后板端按 J5 查相机安装表（5° 一项、线性插值）
        rng = np.random.default_rng(4)
        model = ts.ap._model()
        for _ in range(20):
            q = list(np.asarray(Q0) + rng.uniform(-40, 40, 6) * [1, 1, 1, 1, 1.4, 0])
            rc, oc = self.ns["_tk_cam"](self.p, q)[:2]
            T = camera_transform(np.asarray(q), model)
            np.testing.assert_allclose(rc, T[:3, :3], atol=2e-5)
            np.testing.assert_allclose(oc, T[:3, 3], atol=2e-3)

    def test_wrist_jacobian_matches_finite_difference(self):
        # 误差 e = P(q) − P*(d, J5) 对 J1～J5：含相机安装斜率与目标随 J5 的变化；J4 / J5 轴都过腕心
        ns, p = self.ns, self.p
        X = list(ahead(60, 15, 10))

        def err(q):
            rc, oc = ns["_tk_cam"](p, q)[:2]
            return np.asarray(ns["_tk_tv"](rc, ns["_tk_add"](X, oc, -1.0))) - ns["_tk_target"](p, 30.0, q[4])
        for q in (list(Q0), list(np.asarray(Q0) + [8, -10, 12, 20, -15, 0])):
            J = np.asarray(ns["_tk_jac_q"](p, q, X, [0, 1, 2, 3, 4], 30.0)[0])
            for k in range(5):
                h = np.zeros(6)
                h[k] = 1e-3
                num = (err(list(np.asarray(q) + h)) - err(list(np.asarray(q) - h))) / 2e-3
                np.testing.assert_allclose(J[:, k], num, atol=2e-3)

    def test_unit_weights_reproduce_the_10_23_solver(self):
        rng = np.random.default_rng(5)
        p = dict(ts.TRACK_DEFAULTS)
        for _ in range(10):
            J, e = rng.normal(0, 4, (3, 3)), rng.normal(0, 10, 3)
            old = -p["gain"] * np.linalg.solve(J.T @ J + p["damping"] ** 2 * np.eye(3), J.T @ e)
            np.testing.assert_allclose(self.ns["_tk_dq"](p, J.tolist(), e.tolist()), old, atol=1e-9)

    def test_target_keeps_the_wrist_frame_relation_across_j5(self):
        # 参考帧在 J5 = 30° 时拍：目标换到任意 J5 下，在腕部坐标系里都是同一点（相机安装随 J5 微变）
        p = ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile(), reference_j5=30.0)
        pts = []
        for j5 in (-20.0, 0.0, 12.5, 30.0, 55.0):
            r, t = self.ns["_tk_mount"](p, j5)
            pts.append(np.asarray(r) @ self.ns["_tk_target"](p, 0.0, j5) + t)
        np.testing.assert_allclose(pts, [pts[0]] * len(pts), atol=1e-2)
        self.assertGreater(np.linalg.norm(np.asarray(p["pg"]) - self.p["pg"]), .3)    # 与按起点 J5 算的不同

    def test_jacobian_matches_finite_difference(self):
        ns, p = self.ns, self.p
        X = list(ahead(60, 15, 10))

        def in_camera(q):
            rc, oc = ns["_tk_cam"](p, q)[:2]
            return np.asarray(ns["_tk_tv"](rc, ns["_tk_add"](X, oc, -1.0)))
        for q in (list(Q0), list(np.asarray(Q0) + [8, -10, 12, 0, 0, 0])):
            rc, oc, axes = ns["_tk_cam"](p, q)[:3]
            J = np.asarray(ns["_tk_jac"](rc, axes, X))
            for i in range(3):
                h = np.zeros(6)
                h[i] = 1e-4
                num = (in_camera(list(np.asarray(q) + h)) - in_camera(list(np.asarray(q) - h))) / 2e-4
                np.testing.assert_allclose(J[:, i], num, atol=1e-5)

    def test_reference_box_maps_to_the_grasp_target(self):
        box = ts.sim_reference_box(Q0, offset5())
        P = self.ns["_tk_point"](self.p, box, {})
        np.testing.assert_allclose(P, self.p["pg"], atol=1e-9)        # 参考帧上：面积深度 = 框宽深度
        u, v, w = ts.features(self.p["K"], self.p["pg"])
        self.assertAlmostEqual(u, box[0] + box[2] / 2, places=6)
        self.assertAlmostEqual(v, box[1] + box[3] / 2, places=6)

    def test_targets_recede_up_the_image_with_standoff(self):
        feats = self.p["feature"]
        self.assertEqual(self.p["levels"][0], self.p["standoff_far_mm"])
        self.assertEqual(self.p["levels"][-1], self.p["standoff_final_mm"])
        self.assertTrue(all(a[1] < b[1] for a, b in zip(feats, feats[1:])))     # 越远方块越靠画面上方
        self.assertEqual(ts.check_params(self.p), [])


class ConvergenceTests(unittest.TestCase):
    def test_static_cube_converges_onto_the_gripper(self):
        c = ahead(60, 20)
        res, io, p = run("static", lambda t: (c, 0.0), duration_s=12, stop_on_center=True)
        self.assertEqual(res["status"], "centered", res)
        self.assertEqual(res["standoff_mm"], 0.0)
        self.assertLess(final_error(io, c), 5.0)
        self.assertGreater(res["hz"], 12)

    def test_converges_despite_camera_mount_error(self):
        # 板端用模型、仿真看的是装歪的真实相机：标定误差只影响动态，收敛点由参考帧决定
        c = ahead(60, 20)
        res, io, _ = run("mount", lambda t: (c, 0.0), mount=MOUNT_ERROR, duration_s=12, stop_on_center=True)
        self.assertEqual(res["status"], "centered", res)
        self.assertLess(final_error(io, c), 8.0)

    def test_area_depth_handles_a_rotated_cube_where_width_depth_fails(self):
        c = ahead(60, 20)
        # 方块转 30°：轮廓本身变了，单目色块框的收敛点沿接近方向偏约 1 cm（已知限制，见 docs/VISION_SERVO_TRACKING.md）；
        # 框宽深度则把“轮廓变大”当成“变近”，一路后退到关节限位
        res, io, _ = run("yaw30", lambda t: (c, 30.0), duration_s=15, stop_on_center=True)
        self.assertEqual(res["status"], "centered", res)
        area_error = final_error(io, c)
        self.assertLess(area_error, 15.0)
        # 10-24 起放开 J5 后臂够得到框宽深度给出的错误位置（锁腕时顶关节限位），会“收敛”到偏约 4 cm 处
        res_w, io_w, _ = run("yaw30w", lambda t: (c, 30.0), area=False, duration_s=10, stop_on_center=True)
        self.assertGreater(final_error(io_w, c), 2 * area_error)

    def test_moving_cube_is_followed_at_the_far_standoff(self):
        c = ahead(60, 20)

        def sway(t):
            return c + [0.0, 40.0 * math.sin(2 * math.pi * .25 * t / 1000.0), 0.0], 0.0
        res, io, p = run("sway", sway, duration_s=9)
        late = [ev for ev in io.shown if ev["t"] > 2500]
        self.assertTrue(all(ev["d"] >= p["standoff_far_mm"] - 10 for ev in late))   # 方块在动：不逼近
        self.assertIsNone(res["centered_ms"])
        self.assertEqual(sum(1 for ev in late if ev["box"] is None), 0)              # 一直在画面里
        # 横向跟随：J1 指令跟着方块左右摆（±40 mm 约 ±9°）
        j1 = [cmd[1][0] for cmd in io.sent if cmd[0] > 2500]
        self.assertGreater(max(j1) - min(j1), 10.0)


class StillnessTests(unittest.TestCase):
    def test_slowly_drifting_cube_is_followed_but_not_approached(self):
        # 10-23 实机：手慢慢移动（约 25 mm/s）被当成静止，方块还在动就逼近到 30 mm。现在 < 12 mm/s 持续 0.6 s 才逼近
        c = ahead(60, 20)

        def drift(t):
            return c + [0.0, 20.0 * t / 1000.0 - 60.0, 0.0], 0.0
        res, io, p = run("drift", drift, duration_s=6)
        late = [ev for ev in io.shown if ev["t"] > 1500]
        self.assertTrue(all(ev["d"] >= p["standoff_far_mm"] - 1 for ev in late), [ev["d"] for ev in late][:10])
        self.assertNotIn("closing", [ev["why"] for ev in late])


class RetractTests(unittest.TestCase):
    def test_moving_needs_displacement_or_two_frames_once_near(self):
        ns = ts.board_namespace()
        p = dict(ts.TRACK_DEFAULTS)
        f = ns["_tk_moving"]
        a = [0.0, 0.0, 0.0]
        self.assertFalse(f(p, 20.0, [9.0, 0, 0], a, 2, True))          # 没超速：不退
        self.assertFalse(f(p, 40.0, [2.6, 0, 0], a, 1, True))          # 10-23 12.6 s：单帧超速、只偏 2.6 mm
        self.assertTrue(f(p, 40.0, [2.6, 0, 0], a, 2, True))           # 连续两帧超速
        self.assertTrue(f(p, 28.0, [6.0, 0, 0], a, 1, True))           # 偏离超过 5 mm
        self.assertTrue(f(p, 40.0, [0.0, 0, 0], a, 1, False))          # 远留距跟随：照常判动
        self.assertTrue(f(p, 40.0, [0.0, 0, 0], None, 1, True))        # 没有对准位置：按超速判
        # 仿真里造不出“偏离 < 5 mm 却超速”的单帧（实机那次与臂在动、图像/关节时间对不齐有关），
        # 用 10-23 第 5 次实机记录离线回放核对：4.2 / 17.5 / 18.7 s 的真实移动照退，12.6 s 的误退消失


class TimingTests(unittest.TestCase):
    def test_duration_counts_from_first_lock(self):
        # 10-23 第二次实机：方块一直没进画面，30 s 全花在搜索上。时长改为从锁定算
        c = ahead(60, 20)

        def late(t):
            return None if t < 4000 else (c, 0.0)
        res, io, p = run("late", late, duration_s=3)
        self.assertEqual(res["status"], "done")
        self.assertGreaterEqual(res["locked_ms"], 3900)
        self.assertGreater(res["elapsed_ms"], res["locked_ms"] + 3000)
        self.assertTrue(all(ev["why"] == "search" for ev in io.shown if ev["t"] < 3900))

    def test_never_seen_ends_at_search_timeout(self):
        res, io, p = run("never", lambda t: None, duration_s=3, search_timeout_ms=2000)
        self.assertEqual(res["status"], "lost")
        self.assertIsNone(res["locked_ms"])
        self.assertEqual(io.sent, [])                                            # 没看到就不动


class SafetyTests(unittest.TestCase):
    def _commands_ok(self, io, p):
        ns = ts.board_namespace()
        prev = list(p["q0"])
        ctl = p["joints"]
        for t, cmd, measured in io.sent:
            self.assertEqual([cmd[i] for i in range(6) if i not in ctl],
                             [p["q0"][i] for i in range(6) if i not in ctl])          # 不参与控制的关节不动
            self.assertLessEqual(max(abs(cmd[i] - prev[i]) for i in ctl), p["max_step_deg"] + 1e-6)
            # 领先实测（限幅用的是本轮读到的关节，下发时臂又走了一点：留 0.6°）
            self.assertLessEqual(max(abs(cmd[i] - measured[i]) for i in ctl), p["max_lead_deg"] + .6)
            self.assertIsNone(ns["_tk_check"](p, cmd, prev), (t, cmd))
            prev = cmd

    def test_every_command_respects_step_lead_and_safety(self):
        c = ahead(60, 20)

        def sway(t):
            return c + [0.0, 40.0 * math.sin(2 * math.pi * .25 * t / 1000.0), 0.0], 0.0
        for key, cube in (("static", lambda t: (c, 0.0)), ("sway", sway)):
            res, io, p = run(key, cube, duration_s=12, stop_on_center=key == "static")
            self.assertGreater(len(io.sent), 20)
            self._commands_ok(io, p)

    def test_check_rejects_window_area_height_and_limits(self):
        ns = ts.board_namespace()
        p = ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile(), **BOX)
        self.assertIsNone(ns["_tk_check"](p, list(Q0), list(Q0)))
        # free 默认不设关节窗口；显式给窗口（如 --j1-window 收紧）时照样拦
        windowed = dict(p, window_deg=[90.0, 180.0, 180.0, 45.0, 60.0, 0.0])
        self.assertEqual(ns["_tk_check"](windowed, list(np.asarray(Q0) + [100, 0, 0, 0, 0, 0]), list(Q0)), "window")
        self.assertEqual(ns["_tk_check"](windowed, list(np.asarray(Q0) + [0, 0, 0, 0, 65, 0]), list(Q0)), "window")
        self.assertNotEqual(ns["_tk_check"](p, list(np.asarray(Q0) + [0, 0, 0, 0, 65, 0]), list(Q0)), "window")
        paper = ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile(), workspace="paper")
        self.assertEqual(ns["_tk_check"](paper, list(np.asarray(Q0) + [50, 0, 0, 0, 0, 0]), list(Q0)), "window")
        self.assertEqual(ns["_tk_check"](paper, list(Q0), list(Q0)), "area")      # 10-05 摆放下起点夹爪在纸面盒外
        self.assertEqual(ns["_tk_check"](dict(p, min_height_mm=200.0), list(Q0), list(Q0)), "height")
        near_limit = list(Q0)
        near_limit[2] = 179.5                                                        # J3 上限 180，留 1° 余量
        self.assertEqual(ns["_tk_check"](p, near_limit, list(Q0)), "joint")
        self.assertEqual(ns["_tk_check"](dict(p, link_clear_mm=300.0), list(Q0), list(Q0)), "link")

    def test_cube_lowered_below_the_height_limit_is_not_chased(self):
        def low(t):
            return ahead(60, 0, -150 * min(1.0, t / 4000.0)), 0.0
        # 关节窗口放宽，让离纸高度 / 包络余量先起作用
        res, io, p = run("low", low, duration_s=9)
        self._commands_ok(io, p)
        reasons = {ev["v"] for ev in io.shown if ev["why"] == "limit"}
        self.assertTrue(reasons & {"height", "clearance"}, reasons)
        board = np.asarray(p["board"])
        for _, cmd, _ in io.sent:
            grip = np.linalg.inv(board) @ np.r_[ts.grip_center(cmd), 1.0]
            self.assertGreaterEqual(-grip[2], p["min_height_mm"] - 1e-6)

    def test_lost_cube_backs_off_then_ends(self):
        c = ahead(60, 20)

        def gone(t):
            return None if t > 7000 else (c, 0.0)
        res, io, p = run("gone", gone, duration_s=30)
        self.assertEqual(res["status"], "lost")
        self.assertEqual(res["standoff_mm"], p["standoff_far_mm"])                    # 退回远留距
        whys = [ev["why"] for ev in io.shown if ev["t"] > 7000]
        self.assertIn("retract", whys)
        self.assertIn("lost", whys)
        last_cmd = io.sent[-1][0]
        self.assertLess(last_cmd, 7000 + p["lost_end_ms"])                           # 丢失后不再乱动
        self._commands_ok(io, p)


class WristTests(unittest.TestCase):
    """10-24 放开 J5：方块抬高 / 靠近底座时 J2、J3 顶限位，任务转给 J5（相机俯仰）。"""

    @staticmethod
    def _ramp(c1):
        c0 = ahead(60)

        def cube(t):
            s = min(1.0, max(0.0, (t - 1500.0) / 4500.0))
            return c0 + (c1 - c0) * s, 0.0
        return cube

    def test_raised_cube_near_the_base_needs_j5(self):
        # 10-24 实机：方块被拿到靠底座且高于夹爪处，J2 顶 −74°、J3 顶 178°，框顶贴画面上沿
        c1 = ahead(60, 0, 100, dx=-80)
        res_l, io_l, _ = run("up_back_lock", self._ramp(c1), duration_s=14, joints=[0, 1, 2])
        self.assertIsNone(res_l["centered_ms"])
        self.assertIn("joint", {ev["v"] for ev in io_l.shown if ev["why"] == "limit"})
        self.assertGreater(final_error(io_l, c1), 20.0)
        res, io, p = run("up_back", self._ramp(c1), duration_s=14)
        self.assertIsNotNone(res["centered_ms"], res)
        self.assertLess(final_error(io, c1), 8.0)
        self.assertGreater(io.q[4], p["q0"][4] + 1.0)                    # J5 抬起来了（J2 离 −74° 限位留出余量）
        SafetyTests._commands_ok(self, io, p)

    def test_wrist_drifts_back_to_its_start_angle_when_not_needed(self):
        c = ahead(60, 20)
        res, io, p = run("static_long", lambda t: (c, 0.0), duration_s=14)
        self.assertIsNotNone(res["centered_ms"])
        self.assertLess(abs(io.q[4] - p["q0"][4]), 2.0)
        self.assertLess(final_error(io, c), 6.0)

    def test_locked_wrist_option_keeps_j4_to_j6(self):
        c = ahead(60, 20)
        res, io, p = run("static_lock", lambda t: (c, 0.0), duration_s=8, joints=[0, 1, 2])
        self.assertGreater(len(io.sent), 20)
        self.assertTrue(all(cmd[3:] == p["q0"][3:] for _, cmd, _ in io.sent))

    def test_limit_zone_hands_work_to_the_wrist(self):
        ns = ts.board_namespace()
        p = ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile())
        q = list(Q0)
        w0, z0 = ns["_tk_wz"](p, q, p["joints"])
        self.assertEqual(w0, [p["joint_weight"][i] for i in p["joints"]])    # 起点离限位都远：只有腕部回中
        q[2] = 176.0                                                         # J3 离上限（179）3°
        q[4] = Q0[4] + 10.0
        w, z = ns["_tk_wz"](p, q, p["joints"])
        self.assertGreater(w[2], 10 * w0[2])
        self.assertLess(z[2], 0.0)                                           # 推离上限
        self.assertAlmostEqual(z[3], -p["rest_gain"] * 10.0)                 # J5 回起点角


class WorkspaceTests(unittest.TestCase):
    """10-24 自由工作区：不限纸面盒，J1 ±90°；另加底座立柱、肘部 / 腕心离桌、纸面外保守桌面。"""

    def test_free_workspace_follows_beyond_the_paper(self):
        c1 = ahead(60, 250, 0, dx=-60)
        res_p, io_p, _ = run("side_paper", WristTests._ramp(c1), duration_s=14, workspace="paper", **BOX)
        self.assertIsNone(res_p["centered_ms"])
        self.assertTrue({ev["v"] for ev in io_p.shown if ev["why"] == "limit"} & {"window", "area"})
        res, io, p = run("side_free", WristTests._ramp(c1), duration_s=14, paper_box_mm=None)   # run() 默认带测试纸面盒
        self.assertIsNotNone(res["centered_ms"], res)
        self.assertLess(final_error(io, c1), 20.0)                       # 相对转了约 47°：单目框的已知偏差约 1 cm
        self.assertGreater(io.q[0], 40.0)
        SafetyTests._commands_ok(self, io, p)

    def test_free_workspace_has_no_joint_windows(self):
        # 10-24 用户要求解除 free 工作区的关节转角窗口：只剩固件限位（留 1°），paper 仍是 ±45°
        from canmv.retreat_safety import JOINT_MAX, JOINT_MIN
        ns = ts.board_namespace()
        ref = ts.sim_reference_box(Q0, offset5())
        p = ts.track_params(Q0, ref, profile=ts.sim_profile())
        far = list(Q0)
        far[0] = Q0[0] + 120.0                                               # 原 free 窗口 ±90° 会拦
        self.assertNotEqual(ns["_tk_check"](p, far, far), "window")
        edge = list(Q0)
        edge[0] = JOINT_MAX[0] - p["limit_margin_deg"] + 0.5                 # 固件限位仍然生效
        self.assertEqual(ns["_tk_check"](p, edge, edge), "joint")
        for i in p["joints"]:
            self.assertGreaterEqual(p["window_deg"][i], JOINT_MAX[i] - JOINT_MIN[i])
        paper = ts.track_params(Q0, ref, profile=ts.sim_profile(), **ts.WORKSPACES["paper"])
        self.assertEqual(ns["_tk_check"](paper, far, far), "window")

    def test_base_column_link_and_table_guards(self):
        ns = ts.board_namespace()
        p = ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile(),
                            window_deg=[180.0] * 6)
        near_base = [0.0, -74.0, 148.0, Q0[3], 70.0, 0.0]                    # 夹爪中心离 J1 轴 107 mm、高 72 mm
        self.assertEqual(ns["_tk_check"](p, near_base, near_base), "base")
        self.assertIsNone(ns["_tk_check"](dict(p, base_radius_mm=0.0), near_base, near_base))
        # 10-05 摆放下起点夹爪中心在纸面盒外：离桌高度另按水平面算，水平面抬高就拒；纸面盒放大到包住它就只看纸面平面
        high = dict(p, table_z_mm=p["table_z_mm"] + 500.0)
        self.assertEqual(ns["_tk_check"](high, list(Q0), list(Q0)), "height")
        self.assertIsNone(ns["_tk_check"](dict(high, table_box_mm=[-1e4, -1e4, 1e4, 1e4]), list(Q0), list(Q0)))

    def test_return_route_back_to_start(self):
        ns = ts.board_namespace()
        res, io, p = run("side_free", WristTests._ramp(ahead(60, 250, 0, dx=-60)), duration_s=14, paper_box_mm=None)
        after = [float(v) for v in io.q]
        route = ts.return_route(p, after, list(Q0), ns)
        self.assertIsNotNone(route)
        self.assertEqual(route[-1], [float(v) for v in Q0])
        self.assertIsNone(ts.return_route(dict(p, table_z_mm=p["table_z_mm"] + 500.0), after, list(Q0), ns))


class _ScriptIO:
    """固定关节、按脚本给框的板端 IO（测检测分支）。"""

    def __init__(self, q, boxes):
        self.q, self.boxes, self.t, self.t_frame = list(q), list(boxes), 0, 0
        self.sent, self.shown = [], []

    def now(self):
        return self.t

    def sense(self):
        self.t += 66
        self.t_frame = self.t
        return self.boxes.pop(0) if self.boxes else None

    def joints(self):
        return list(self.q)

    def q_at(self, t):
        return list(self.q)

    def send(self, q):
        self.sent.append(list(q))

    def show(self, ev, q):
        self.shown.append(ev)

    def emit(self, ev):
        pass


class DetectionTests(unittest.TestCase):
    def setUp(self):
        self.p = ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile(),
                                 duration_s=.9, emit_every=1, **BOX)
        self.ns = ts.board_namespace()

    def test_sudden_width_jump_is_ignored_until_it_persists(self):
        good = (180, 60, 60, 80, 3600)
        jump = (170, 60, 90, 80, 5400)                       # 宽 1.5 倍：遮挡 / 合并
        io = _ScriptIO(Q0, [good] * 4 + [jump] * 7)
        self.ns["_tk_servo"](self.p, io)
        whys = [ev["why"] for ev in io.shown]
        self.assertEqual(whys[4:9], ["size"] * 5)
        self.assertNotEqual(whys[9], "size")                # 持续 5 帧后接受（方块真的转了 / 变近了）

    def test_clipped_box_is_followed_with_remembered_width(self):
        io = _ScriptIO(Q0, [(180, 60, 60, 80, 3600)] * 3 + [(0, 60, 30, 80, 1800)] * 2)
        self.ns["_tk_servo"](self.p, io)
        self.assertEqual([ev["why"] for ev in io.shown][3:5], ["edge_follow"] * 2)

    def test_summarize_capture(self):
        rows = [(150 + i % 2, 120, 86, 100, 8000 + 20 * (i % 3)) for i in range(15)]
        ref, problems = ts.summarize_capture(rows, 15)
        self.assertEqual(problems, [])
        self.assertEqual(ref["box"], [150.0, 120.0, 86.0, 100.0])
        _, problems = ts.summarize_capture([(150 + 5 * (i % 2), 120, 86, 100, 8000) for i in range(15)], 15)
        self.assertTrue(problems)                            # 不稳
        _, problems = ts.summarize_capture([(150, 150, 86, 90, 8000)] * 15, 15)
        self.assertTrue(problems)                            # 下沿出画面
        self.assertTrue(ts.summarize_capture([(150, 120, 86, 100, 8000)] * 3, 15)[1])

    def test_summarize_capture_takes_the_last_steady_window(self):
        # 带时间戳的板端格式：前 20 帧夹爪还在收紧（晃），后 25 帧静止
        shaky = [(66 * i, 140 + 6 * (i % 3), 118, 86, 100, 7000 + 300 * (i % 2)) for i in range(20)]
        still = [(66 * (20 + i), 152 + i % 2, 121, 86, 100, 8000 + 10 * (i % 2)) for i in range(25)]
        ref, problems = ts.summarize_capture(shaky + still, 15)
        self.assertEqual(problems, [])
        self.assertEqual(ref["box"][1], 121.0)
        self.assertLessEqual(ref["box_spread_px"], 1.0)

    def test_import_capture_reference_uses_closed_frames(self):
        import json
        import tempfile
        from unittest import mock
        # 10-23 实机闭合帧的形状：框稳定、像素数跳动约 ±9%
        hits = [[185, 178, 141, 128, 88 + i % 2, 100, 5800 + 110 * i] for i in range(10)]
        record = {"status": "completed", "color": "BLUE", "time": "t", "at_grasp_joints": [0.0] * 6,
                  "cube_board_mm": [91.6, 55.6, -25.0], "closed": {"hits": hits}}
        with tempfile.TemporaryDirectory() as tmp:
            src = pathlib.Path(tmp) / "reference.json"
            src.write_text(json.dumps(record), encoding="utf-8")
            target = pathlib.Path(tmp) / "track_servo_reference_BLUE.json"
            with mock.patch.object(ts, "reference_path", return_value=target):
                ref, path = ts.import_capture_reference(src, "BLUE")
                self.assertEqual(ts.load_reference_box("BLUE")[0][:4], [141.0, 128.0, 88.5, 100.0])
            self.assertEqual(path, target)
            self.assertAlmostEqual(ref["pixels"], 6295.0)
            with self.assertRaises(ts.GraspPreflightError):
                ts.import_capture_reference(src, "RED")                     # 颜色不符

    def test_reference_j5_comes_from_the_reference_file(self):
        import json
        import tempfile
        from unittest import mock
        track = {"box": [141, 128, 88.5, 100], "pixels": 6295, "color": "BLUE",
                 "joints": [-1.2, 41.3, 93.0, 2.74, 9.99, 0.0]}
        approach = {"closed_box": [141, 128, 229.5, 228], "grasp_joints": [0.03, 49.9, 80.0, 2.74, 12.5, 0.0]}
        with tempfile.TemporaryDirectory() as tmp:
            tmp = pathlib.Path(tmp)
            track_path, approach_path = tmp / "track.json", tmp / "approach.json"
            track_path.write_text(json.dumps(track), encoding="utf-8")
            approach_path.write_text(json.dumps(approach), encoding="utf-8")
            with mock.patch.object(ts, "reference_path", return_value=track_path):
                box, _source, j5 = ts.load_reference_box("BLUE", path=approach_path)
                self.assertEqual(box[4], 6295.0)
                self.assertAlmostEqual(j5, 9.99)                            # 跟踪专用参考：joints
            with mock.patch.object(ts, "reference_path", return_value=tmp / "missing.json"):
                box, _source, j5 = ts.load_reference_box("BLUE", path=approach_path)
                self.assertIsNone(box[4])
                self.assertAlmostEqual(j5, 12.5)                            # 退回斜向接近参考：grasp_joints
            del track["joints"]
            track_path.write_text(json.dumps(track), encoding="utf-8")
            with mock.patch.object(ts, "reference_path", return_value=track_path):
                self.assertIsNone(ts.load_reference_box("BLUE", path=approach_path)[2])   # 没记录 → 按起点 J5
            track["joints"] = [0, 0, 0, 0, 500.0, 0]
            track_path.write_text(json.dumps(track), encoding="utf-8")
            with mock.patch.object(ts, "reference_path", return_value=track_path):
                with self.assertRaises(ValueError):
                    ts.load_reference_box("BLUE", path=approach_path)        # J5 越过固件限位

    def test_main_passes_reference_j5_to_track_params(self):
        """实机入口：参考帧拍摄时的 J5 必须交给 track_params（放开 J5 后不能按起点 J5 换算参考关系）。"""
        import json
        import tempfile
        from unittest import mock

        import upload_canmv_files

        start = list(ag.BOARD_OBSERVATION_POSES[0])

        class FakeRunner:
            motion_count = 0

            def __init__(self, port, emit=None):
                pass

            def value(self, expr):
                if expr.endswith(".state"):
                    return "READY"
                if "local_gripper" in expr:
                    return {"last_cli_pulse_us": 2000, "pwm_active": True}
                if "protocol.profile" in expr:
                    return "stream"
                return None

            def lock(self):
                pass

        class FakeSerial:
            def __init__(self, **kwargs):
                pass

            def open(self):
                pass

            def close(self):
                pass

        class Stop(Exception):
            pass

        seen = {}

        def capture(*args, **kwargs):
            seen.update(kwargs)
            raise Stop()

        ref_j5 = start[4] + 7.5
        with tempfile.TemporaryDirectory() as tmp:
            tmp = pathlib.Path(tmp)
            ref_path = tmp / "track_servo_reference_BLUE.json"
            ref_path.write_text(json.dumps({"box": [141, 128, 88.5, 100], "pixels": 6295, "color": "BLUE",
                                            "joints": start[:4] + [ref_j5, 0.0]}), encoding="utf-8")
            with mock.patch.object(ag, "require_no_board_alignment_hold"), \
                    mock.patch.object(ag, "require_operator_override_evidence", return_value={}), \
                    mock.patch.object(ag, "GraspRunner", FakeRunner), \
                    mock.patch.object(ag, "_stable_joints", return_value=start), \
                    mock.patch("serial.Serial", FakeSerial), \
                    mock.patch.object(upload_canmv_files, "enter_friendly_repl"), \
                    mock.patch.object(upload_canmv_files, "prepare_hot_deploy"), \
                    mock.patch.object(ts, "reference_path", return_value=ref_path), \
                    mock.patch.object(ts, "track_params", side_effect=capture), \
                    mock.patch.object(ts, "OUT", tmp / "out"), \
                    mock.patch("builtins.print"):
                with self.assertRaises(Stop):
                    ts.main(["--plan-only"])
            record = json.loads(next((tmp / "out").glob("track_*.json")).read_text(encoding="utf-8"))
        self.assertAlmostEqual(seen["reference_j5"], ref_j5)
        self.assertAlmostEqual(record["reference"]["j5_deg"], ref_j5)
        self.assertEqual(record["status"], "aborted")

    def test_capture_closes_records_then_opens_the_gripper(self):
        import types
        ns = ts.board_namespace()
        log = []

        class FakeIO:
            def __init__(self, color, speed):
                self.t, self.hud = 0, None
                self.s = types.SimpleNamespace(snapshot=self.snap)
                self.c = types.SimpleNamespace(arm_motion=lambda *a: log.append("arm"),
                                               disarm=lambda: log.append("disarm"))
                self.api = types.SimpleNamespace(joint_angles=lambda *a: list(Q0))

            def snap(self, **kw):
                self.t += 50
                return None

            def now(self):
                return self.t

            def close(self):
                log.append("close")

        gripper = types.ModuleType("local_gripper")
        gripper.set_pulse_us = lambda us: (log.append(us), {"last_cli_pulse_us": us, "pwm_active": True})[1]
        sensor = types.ModuleType("media.sensor")
        sensor.CAM_CHN_ID_2 = 2
        media = types.ModuleType("media")
        media.sensor = sensor
        ns["_ApIO"] = FakeIO
        ns["_vs_blob"] = lambda img, color, roi: (190, 180, 150, 130, 86, 100, 8000)
        saved = {k: sys.modules.get(k) for k in ("local_gripper", "media", "media.sensor")}
        sys.modules.update({"local_gripper": gripper, "media": media, "media.sensor": sensor})
        try:
            out = ns["_tk_capture"]("BLUE", ts.capture_hud_params(Q0), 1, 1100, 2000, 1000)
        finally:
            for k, v in saved.items():
                if v is None:
                    sys.modules.pop(k, None)
                else:
                    sys.modules[k] = v
        self.assertEqual(log, ["arm", 1100, 2000, "disarm", "close"])      # 先夹后放，授权收回，相机归还
        self.assertEqual(out["stats"]["capture"]["hits"], out["stats"]["capture"]["frames"])
        self.assertEqual(len(out["rows"]), 20)                               # 只记夹住后的 1 s（50 ms 一帧）
        self.assertEqual(out["rows"][0][1:], (150, 130, 86, 100, 8000))


class HudTests(unittest.TestCase):
    def test_every_track_reason_has_a_phase_action_and_ascii_detail(self):
        ns, _, _ = servo_hud.preview_namespace(fonts=False)
        p = ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile(), **BOX)
        for why in ts.REASONS:
            self.assertIn(why, ns["_HPHASE"], why)
            self.assertIn(why, ns["_HACT"], why)
            text = ns["_hdetail"](why, 12, {"k": 3}, p)
            self.assertTrue(text, why)
            self.assertEqual(text, servo_hud.ascii_text(text, 999), why)

    def test_same_lcd_interface_replays_tracking_events(self):
        c = ahead(60, 20)
        res, io, p = run("static", lambda t: (c, 0.0), duration_s=12, stop_on_center=True)
        ns, clock, display = servo_hud.preview_namespace()
        hud = ns["_Hud"](True)
        hud.control(p, "BLUE")
        for ev in io.shown:
            clock.ms = ev["t"]
            hud.event(ev)
            hud.set_stage("ACT")
            hud.tick(ev["q"], force=True)
            self.assertTrue(hud.ok, hud.error)
        hud.finish(res)
        texts = [c[3] for c in display.shown.calls if c[0] == "text"]
        self.assertIn("VISUAL SERVO", texts)                 # 同一套界面
        self.assertIn("TRACK ERROR", texts)
        self.assertIn("Target Centered", texts)
        self.assertTrue(any(t.startswith("standoff ") for t in texts), texts)
        self.assertTrue(any(t.endswith(" Hz") for t in texts), texts)
        # 准星画在当前留距档的目标特征上（LCD = 处理分辨率 ×2）
        fx, fy = p["feature"][io.shown[-1]["k"]]
        X, Y = int(fx * 2), int(fy * 2)
        self.assertIn(("line", X - 9, Y, X - 22, Y), [c[:5] for c in display.shown.calls if c[0] == "line"])

    def test_approach_servo_hud_text_is_unchanged(self):
        ns, _, display = servo_hud.preview_namespace(fonts=False)
        hud = ns["_Hud"](True)
        p = {"feature": [[180.0, 40.0]] * 3, "roi": [[100, 0, 200, 200]] * 3, "tol_px": 1.5, "max_mm": 10.0,
             "dwell_ms": 250, "lost_timeout_ms": 2500, "hud_path": [[50, 65], [40, 57], [30, 49]]}
        hud.control(p, "RED")
        hud.event({"t": 0, "k": 1, "s": "APPROACH", "q": [0.0] * 6, "box": [150, 60, 80, 80], "e": [3.0, 4.0],
                   "off": [1.0, 2.0], "est": [1.0, 2.0], "why": "align", "v": None, "age": 0})
        hud.tick(force=True)
        texts = [c[3] for c in display.shown.calls if c[0] == "text"]
        for expected in ("CORRECTION", "used 2.2 / 10 mm", "settle 250 ms", "back 40 mm", "height 57 mm"):
            self.assertIn(expected, texts)


class BoardSourceTests(unittest.TestCase):
    def test_compacted_board_source_behaves_the_same(self):
        source, tag = ts.board_source()
        self.assertEqual(len(tag), 12)
        ns = {}
        exec(source, ns)
        c = ahead(60, 20)
        rb = ts.sim_reference_box(Q0, offset5())
        p = ts.track_params(Q0, rb, profile=ts.sim_profile(), duration_s=6, stop_on_center=True, **BOX)
        a = ns["_tk_servo"](p, ts.TrackSim(Q0, lambda t: (c, 0.0), seed=3))
        b = ts.board_namespace()["_tk_servo"](p, ts.TrackSim(Q0, lambda t: (c, 0.0), seed=3))
        self.assertEqual({k: v for k, v in a.items()}, {k: v for k, v in b.items()})

    def test_params_survive_repr_round_trip(self):
        import ast
        p = ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile(), **BOX)
        self.assertEqual(ast.literal_eval(repr(p)), p)       # 板端调用用 repr 传参：不能有 numpy 类型

    def test_cli_motion_gate(self):
        with self.assertRaises(SystemExit):
            ts.main([])                                      # 不给口令不动臂
        with self.assertRaises(SystemExit):
            ts.main(["--speed", "45", "--execute", "I_UNDERSTAND_MOTION"])
        with self.assertRaises(SystemExit):
            ts.main(["--standoff-final", "80", "--standoff-far", "60", "--plan-only"])
        with self.assertRaises(SystemExit):
            ts.main(["--accel", "400", "--plan-only"])
        with self.assertRaises(SystemExit):
            ts.main(["--io", "fibre", "--plan-only"])
        with self.assertRaises(SystemExit):
            ts.main(["--joints", "1236", "--plan-only"])     # J6 只转夹爪，不参与
        with self.assertRaises(SystemExit):
            ts.main(["--workspace", "room", "--plan-only"])
        with self.assertRaises(SystemExit):
            ts.main(["--j1-window", "400", "--plan-only"])

    def test_params_reject_bad_joint_sets(self):
        rb = ts.sim_reference_box(Q0, offset5())
        for joints in ([0, 1, 4], [0, 1, 2, 5]):
            with self.assertRaises(ValueError):
                ts.track_params(Q0, rb, profile=ts.sim_profile(), joints=joints)
        with self.assertRaises(ValueError):
            ts.track_params(Q0, rb, profile=ts.sim_profile(), workspace="room")


# ---------------------------------------------------------------- 流式下发（10-24，主控流式固件）
class _FakeTime:
    def __init__(self):
        self.us = 10_000_000

    def ticks_us(self):
        return self.us

    def ticks_ms(self):
        return self.us // 1000

    def ticks_diff(self, a, b):
        return a - b

    def ticks_add(self, a, b):
        return a + b


class _FakeState:
    def __init__(self, joints, rejected=False, halted=False, fault=0, tracking_error_deg=0.0):
        self.joints, self.rejected, self.halted, self.fault = tuple(joints), rejected, halted, fault
        self.tracking_error_deg = tracking_error_deg


class _FakeSession:
    def __init__(self):
        self.sent, self.reject_next, self.history, self.asked = [], False, None, None
        self.last_state = _FakeState(Q0)

    def exchange(self, q, v=None):
        self.sent.append((list(q), None if v is None else list(v)))
        if self.reject_next:
            # 被拒：主控不采纳，回读的是实测（这里假定臂停在已采纳的目标上）
            self.last_state = _FakeState(self.measured, rejected=True)
        else:
            self.last_state = _FakeState(q)
        self.reject_next = False
        return self.last_state

    @property
    def measured(self):
        return [v + .3 for v in Q0[:3]] + list(Q0[3:])

    def poll(self):
        return self.last_state

    def joints_at_local(self, raw):
        self.asked = raw
        return self.history


class StreamIOTests(unittest.TestCase):
    def make_io(self):
        ns = ts.board_namespace()
        io = object.__new__(ns["_TkStreamIO"])
        io.time = _FakeTime()
        io.t_start = io.time.ticks_ms()
        io.ss = _FakeSession()
        io.p = dict(ts.TRACK_DEFAULTS)
        io.target, io.qh, io.t_frame, io.t_frame_us = list(Q0), [], 0, None
        io.q_send, io.v_send, io.t_send, io.t_x = list(Q0), [0.0] * 6, io.time.us, io.time.us
        io.sends = io.idles = io.rejects = io.fallbacks = io.keepalives = 0
        return io

    def test_keepalive_only_fires_in_slow_frames(self):
        # 10-24 实机：最慢一帧 310 ms > 看门狗 300 ms → 停机。慢帧中途离上次交换超过 120 ms 就补一包保持
        io = self.make_io()
        io.time.us += 100_000
        io.keepalive()
        self.assertEqual(io.ss.sent, [])
        io.time.us += 30_000
        io.keepalive()
        self.assertEqual(len(io.ss.sent), 1)
        self.assertEqual((io.keepalives, io.idles), (1, 1))
        io.time.us += 50_000
        io.keepalive()                                           # 刚补过，不重复发
        self.assertEqual(len(io.ss.sent), 1)
        io.time.us += 100_000
        q = list(Q0)
        q[0] += .2
        io.send(q)                                               # 正常下发也算喂过
        io.time.us += 100_000
        io.keepalive()
        self.assertEqual(len(io.ss.sent), 2)

    def test_send_feeds_velocity_from_the_last_accepted_target(self):
        io = self.make_io()
        io.time.us += 50_000
        q = list(Q0)
        q[0] += .5
        self.assertTrue(io.send(q))
        sent_q, sent_v = io.ss.sent[-1]
        self.assertEqual(sent_q, q)
        self.assertAlmostEqual(sent_v[0], 10.0)                 # 0.5° / 50 ms
        self.assertEqual(sent_v[1:], [0.0] * 5)
        io.time.us += 50_000
        q2 = list(q)
        q2[1] -= 3.0                                             # 60°/s → 钳到 stream_max_vel
        io.send(q2)
        self.assertAlmostEqual(io.ss.sent[-1][1][1], -io.p["stream_max_vel"])
        self.assertEqual(io.target, q2)

    def test_rejected_target_is_replaced_by_a_hold_that_feeds_the_watchdog(self):
        # 10-24 实机：被拒的指令不重置主控看门狗，结尾连续 3 帧被拒 → 300 ms 后停机
        io = self.make_io()
        io.time.us += 50_000
        q = list(Q0)
        q[0] += 1.0
        io.ss.reject_next = True
        self.assertFalse(io.send(q))
        self.assertEqual(len(io.ss.sent), 2)                     # 被拒那包 + 立刻补的保持包
        hold, v = io.ss.sent[-1]
        self.assertIsNone(v)
        self.assertEqual(hold, io.ss.measured[:3] + list(Q0[3:]))   # J1～J3 取实测，腕部不变
        self.assertEqual((io.target, io.q_send, io.v_send), (hold, hold, [0.0] * 6))
        self.assertEqual((io.rejects, io.fallbacks), (1, 1))
        self.assertFalse(io.ss.last_state.rejected)              # 保持包被采纳

    def test_lead_limit_leaves_room_for_the_reference_offset(self):
        io = self.make_io()
        self.assertEqual(io.lead_limit(), min(io.p["max_lead_deg"], 4.5))
        io.p["max_lead_deg"] = ts.STREAM_MAX_LEAD_DEG
        self.assertEqual(io.lead_limit(), ts.STREAM_MAX_LEAD_DEG)
        io.ss.last_state = _FakeState(Q0, tracking_error_deg=1.5)
        self.assertAlmostEqual(io.lead_limit(), 3.0)             # 4.5 − 1.5：目标离参考 ≤ 4.5° < 5°
        io.ss.last_state = _FakeState(Q0, tracking_error_deg=4.4)
        self.assertAlmostEqual(io.lead_limit(), .5)

    def test_idle_holds_where_the_controller_extrapolated_to(self):
        io = self.make_io()
        io.time.us += 50_000
        q = list(Q0)
        q[0] += .5
        io.send(q)                                               # 10°/s 前馈
        io.time.us += 80_000                                     # 下一帧 80 ms 后才来：主控只外推 50 ms
        io.idle(q)
        hold, v = io.ss.sent[-1]
        self.assertIsNone(v)
        self.assertAlmostEqual(hold[0], q[0] + .5)
        self.assertEqual(io.v_send, [0.0] * 6)
        io.time.us += 60_000
        io.idle(q)
        self.assertAlmostEqual(io.ss.sent[-1][0][0], q[0] + .5)  # 再保持不再外推
        self.assertEqual(io.idles, 2)

    def test_fault_names_and_frame_time_interpolation(self):
        io = self.make_io()
        self.assertIsNone(io.fault())
        for code, name in ((1, "watchdog"), (2, "motor stale"), (3, "tracking"), (9, "fault 9")):
            io.ss.last_state = _FakeState(Q0, halted=True, fault=code)
            self.assertEqual(io.fault(), name)
        io.t_frame, io.t_frame_us = 500, 3_000_000
        io.ss.history = tuple(v + 1 for v in Q0)
        self.assertEqual(io.q_at(455), [v + 1 for v in Q0])
        self.assertEqual(io.ss.asked, 3_000_000 - 45_000)        # 帧时刻往前推 img_lag
        io.ss.history = None
        self.assertEqual(io.q_at(455), list(Q0))                 # 历史外：退回读数插值（没有读数时取目标）


class _StreamSim(ts.TrackSim):
    """仿真 IO 加上流式模式的 fault / idle：halt_ms 后主控锁存，reject 指定第几次下发被拒。"""

    def __init__(self, *args, halt_ms=None, reject=(), **kwargs):
        super().__init__(*args, **kwargs)
        self.halt_ms, self.reject, self.idle_calls, self.sends = halt_ms, set(reject), 0, 0
        self.fault_seen = None

    def fault(self):
        if self.halt_ms is None or self.now() < self.halt_ms:
            return None
        if self.fault_seen is None:
            self.fault_seen = self.now()
        return "watchdog"

    def idle(self, q):
        self.idle_calls += 1

    def send(self, q):
        self.sends += 1
        if self.sends in self.reject:
            return False
        return super().send(q)


class StreamLoopTests(unittest.TestCase):
    def params(self, **kw):
        return ts.track_params(Q0, ts.sim_reference_box(Q0, offset5()), profile=ts.sim_profile(),
                               **dict(BOX, **dict(dict(duration_s=8), **kw)))

    def test_controller_halt_ends_tracking_without_further_commands(self):
        c = ahead(60, 20)
        io = _StreamSim(Q0, lambda t: (c, 0.0), seed=4, halt_ms=2500)
        res = ts.board_namespace()["_tk_servo"](self.params(), io)
        self.assertEqual((res["status"], res["why"], res["why_value"]), ("halted", "halted", "watchdog"))
        self.assertTrue(io.sent)
        # 每帧开头查一次：同一帧里锁存之后的那一包主控自己会拒，查到故障之后不能再发
        self.assertIsNotNone(io.fault_seen)
        self.assertTrue(all(t < io.fault_seen for t, _, _ in io.sent))
        self.assertEqual(io.shown[-1]["why"], "halted")

    def test_rejected_step_keeps_the_old_target_and_still_converges(self):
        c = ahead(60, 20)
        io = _StreamSim(Q0, lambda t: (c, 0.0), seed=5, reject=(2, 3))
        res = ts.board_namespace()["_tk_servo"](self.params(stop_on_center=True, duration_s=20), io)
        self.assertEqual(res["status"], "centered")
        self.assertGreaterEqual(res["limits"], 2)
        self.assertTrue(any(e["why"] == "limit" and e["v"] == "rejected" for e in io.events))

    def test_every_frame_feeds_the_watchdog(self):
        c = ahead(60, 0)
        # 前 1.5 s 方块不在画面（搜索中没有新目标），之后出现、跟踪
        io = _StreamSim(Q0, lambda t: None if t < 1500 else (c, 0.0), seed=6)
        res = ts.board_namespace()["_tk_servo"](self.params(duration_s=4), io)
        # 每帧要么下发新目标、要么发一包保持，不会有一帧什么都不发
        self.assertEqual(io.sends + io.idle_calls, res["iters"])
        self.assertGreater(io.idle_calls, 0)
        self.assertGreater(io.sends, 0)
        self.assertEqual(set(res["slow_ms"]), {"sense", "joints", "compute", "send", "show"})

    def test_keepalive_is_checked_after_capture_and_before_each_safety_check(self):
        c = ahead(60, 20)
        io = _StreamSim(Q0, lambda t: (c, 0.0), seed=7)
        calls = []
        io.keepalive = lambda: calls.append(io.now())
        res = ts.board_namespace()["_tk_servo"](self.params(duration_s=3), io)
        self.assertGreaterEqual(len(calls), res["iters"])        # 每帧取帧后至少一次，安全检查前再各一次

    def test_stream_defaults_fit_the_firmware_limits(self):
        d = ts.TRACK_DEFAULTS
        self.assertEqual(d["io"], "stream")
        self.assertTrue(20 <= d["stream_timeout_ms"] <= 500)
        self.assertTrue(0 < d["stream_max_vel"] <= 60 and 0 < d["stream_max_acc"] <= 300)
        self.assertLess(ts.STREAM_MAX_LEAD_DEG + d["max_step_deg"] * 0, 5.0)   # 固件拒收阈值 5°
        # 最慢一帧（取帧 + 检测 + 界面文字层）也要远小于看门狗
        self.assertGreater(d["stream_timeout_ms"], 2 * d["hud_info_ms"] / 15)


if __name__ == "__main__":
    unittest.main()
