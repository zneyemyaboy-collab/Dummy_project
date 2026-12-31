"""视觉伺服双模式（10-24）：A 视觉伺服抓取、B 保持距离追踪。

    .venv-workbench/Scripts/python.exe tools/servo/servo_modes.py check --distance 80          # 只查参数，不连串口
    .venv-workbench/Scripts/python.exe tools/servo/servo_modes.py hold --color BLUE --distance 80 --execute I_UNDERSTAND_MOTION
    .venv-workbench/Scripts/python.exe tools/servo/servo_modes.py grasp --color BLUE --place 12 --execute I_UNDERSTAND_MOTION

上位机（工作台“视觉伺服”页）用的是同一套函数；命令行与工作台不要同时打开串口。

两种模式共用同一个板端闭环（track_servo._tk_servo：取帧 → 检测 → 方块三维点 → 阻尼最小二乘 → 流式下发，约 25 Hz）。
上位机只做参数、前置检查、监督、显示与停止，不在电脑端另做一层闭环（避免双重闭环、过期指令）：

* 模式 B 保持距离追踪：从主观察位起跟踪，夹爪中心沿接近方向与方块保持 distance_mm（远留距 = 最终留距，
  不逼近、不闭合夹爪）；目标停 → 原地保持，再动 → 继续跟随；结束 / 停止后沿已校验路线回起点。
* 模式 A 视觉伺服抓取（10-24 按用户设想重做，auto_grasp.run(acquire="servo")）：resting 展开到主观察位后板端跟踪
  一路收到留距 0（方块在张开的两指之间，即拍参考帧时夹住的相对位置）→ 原地闭合 → 垂直抬升 → 主观察位复查原位 →
  搬运 → 松爪 → 回 resting。没有观察位六帧锁定、规划和逐点接近。方块在动时在 GRASP_TRACK_FAR_MM 外跟随，
  静止满 stable_s 后以 10 mm/s 收近；深度用“框中心视线与离纸 12.5 mm 平面求交”（方块平放纸面），接近方向误差限幅
  10 mm，离方块 30 mm 内逼近门限收紧到 3 mm。resting 本身不能当跟踪起点：J2 / J3 都顶在折叠限位，要让相机
  低头看画面下方的方块只能再往回折（10-24 仿真 7 个格子第一步全被关节限位挡住）。
  旧版（acquire="track"）：对准到 70 mm 后在对准位六帧锁定、走原抓取链路，命令行 --via-lock 仍可用。

距离是物理量：板端按方块边长 25 mm 与标定内参由框宽算深度，留距 d = 夹爪中心沿接近方向（工具 z）离“夹住方块时的
相对位置”的距离（tools/servo/track_servo.py 文件头）。不是像素距离。

暂停 / 继续：上位机往串口写 b'P' / b'R'，板端循环每帧非阻塞读 stdin；暂停时照常取帧、估计位置、给主控发保持包，
只是不发新目标，暂停时间不计入时长。停止：Ctrl-C（\\x03），流式按加速度上限减速停在原地。
"""

from __future__ import annotations

import time
from dataclasses import asdict, dataclass, replace

import numpy as np

MODE_GRASP = "grasp"          # 模式 A
MODE_HOLD = "hold"            # 模式 B
MODE_LABELS = {MODE_GRASP: "视觉伺服抓取", MODE_HOLD: "保持距离追踪"}

# 模式 A（直接跟踪到夹取位）：远留距 60 mm 跟随，静止后收到 0。10-24 按活动标定 + 蓝块参考帧仿真（主观察位起，
# 方块静止平放 1/2/3/6/7/8/11/12/13/16/17/18/21/22/23 号格）：15 格全部 7～12 s 收敛，夹爪中心离纸 28 mm
# （= 拍参考帧时的夹取高度），安全限制 0 次；方块转 20° 结果相同。
GRASP_TRACK_FAR_MM = 60.0
GRASP_LOCK_MM = 0.0
GRASP_DIRECT_OVERRIDES = {"close_speed_mm_s": 10.0, "min_height_mm": 15.0, "near_mm": 30.0, "gate_near_mm": 3.0,
                          "plane_mm": 12.5, "max_axial_mm": 10.0}
# 模式 B（保持距离追踪）的流式与自适应速度：10-24 实机手持方块中位 14～70 mm/s、峰值 54～358 mm/s，
# 固定 8°/s 跟不上、方块常出画面。速度上限随方块速度与误差自适应（track_servo TRACK_DEFAULTS adapt_*），
# 接近方向误差限幅 15 mm（先把方块留在画面中间、再调距离），加速度 50°/s²、前馈 0.5（80 / 1.0 时 J6 被甩开）
HOLD_STREAM_OVERRIDES = {"stream_max_acc": 50.0, "stream_ff": .5, "max_axial_mm": 15.0, "img_lag_ms": 60}
# 两种模式各自的安全默认值（工作台“恢复默认参数”按当前模式取）
MODE_DEFAULTS = {"grasp": {"max_speed_deg_s": 8.0}, "hold": {"max_speed_deg_s": 25.0}}
# 旧版模式 A 跟踪对准（acquire="track"）：留距 90 mm 跟随、静止后收到 70 mm 对准。
# 10-24 第一次实机用 140 → 120：按当前摆放（10-20 纸面挪近 77 mm）这个距离要把臂往回折（J2 ≈ −70°、J5 抬到 50～77°，
# 远超相机标定覆盖的 J5），方块估计跑到纸面上方 6～10 cm、速度全是噪声，120 s 没对准（docs/VISION_SERVO_DUAL_MODE.md §5.6）。
# 当时的仿真误用了测试夹具的 10-05 旧摆放。按活动标定重新仿真（方块静止平放 2/7/11/12/13/17/22 号格）：
# 140 → 120 一格都不收敛；90 → 70 全部 3.0～6.9 s 收敛、安全限制 0，J2 ≥ −66°、J5 −5～31°，
# 对准位方块框约 57×77 px、在画面中部，完整、不碰夹指遮挡区，适合六帧定位。
LOCK_TRACK_FAR_MM = 90.0
LOCK_TRACK_LOCK_MM = 70.0
# 模式 A 跟踪对准的流式参数。10-24 实机（grasp_9b254ecb…）第一次对准方块静止却用了 86.6 s：估计速度中位数 12 mm/s
# 正好卡在静止阈值上（速度前馈让臂过冲 + 借用相机时图像滞后 60 ms 而不是 31 ms），反复判“在动”退回远留距。
# 模式 A 的方块平放纸面，不需要快速跟随：去掉大部分前馈、降加速度、按实测滞后补偿
GRASP_STREAM_OVERRIDES = {"img_lag_ms": 60, "stream_ff": .3, "stream_max_acc": 30.0}

PAUSE, RESUME = b"P", b"R"
PLACE_AT_SOURCE = ("原位", "原处", "source")      # 放置位置填这些 = 放回抓起的位置（模式 A）


@dataclass(frozen=True)
class TrackSettings:
    """上位机可调参数（安全默认值）；范围见 RANGES，运行前 problems() 必须为空。"""
    color: str = "BLUE"
    distance_mm: float = 80.0          # 模式 B：保持距离
    stable_s: float = 0.8              # 方块静止多久算“稳定”（模式 A 才开始对准 / 模式 B 只用于界面）
    deadband_px: float = 1.0           # 误差死区：≤ 它不发新目标
    sensitivity: float = 0.8           # 跟踪灵敏度 = 板端增益（0.3～1）
    max_speed_deg_s: float = 8.0       # 关节速度上限（主控流式参考轨迹执行）；10-24 实机 10°/s 有过冲，改 8
    lost_timeout_s: float = 8.0        # 连续看不到方块多久结束本轮（之前原地保持、退回远留距）
    duration_s: float = 120.0          # 模式 B：锁定后最长追踪时长；模式 A：等方块静止对准的最长时间

    def problems(self, mode):
        out = []
        if self.color.upper() not in ("RED", "BLUE", "GREEN", "YELLOW"):
            out.append("颜色须为 RED / BLUE / GREEN / YELLOW（手持跟踪建议蓝 / 绿，红块可能误检肤色）")
        for name, (lo, hi, unit) in RANGES.items():
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and np.isfinite(value) and lo <= value <= hi):
                out.append("%s 须在 %g～%g %s（当前 %r）" % (LABELS[name], lo, hi, unit, value))
        if self.deadband_px > TOL_PX:
            out.append("误差死区须 ≤ 收敛容差 %.1f px（否则永远判不了对准）" % TOL_PX)
        if mode not in MODE_LABELS:
            out.append("模式须为 grasp / hold")
        return out

    def board_overrides(self, mode, via_lock=False):
        """→ track_servo.session_params 的覆盖参数。via_lock：旧版模式 A（对准到 70 mm 后锁定、走原链路）。"""
        common = dict(stable_ms=int(self.stable_s * 1000), deadband_px=float(self.deadband_px),
                      gain=float(self.sensitivity), duration_s=float(self.duration_s),
                      lost_end_ms=int(self.lost_timeout_s * 1000),
                      lost_timeout_ms=int(min(2.5, self.lost_timeout_s) * 1000))
        if mode == MODE_GRASP and via_lock:
            return dict(common, standoff_far_mm=LOCK_TRACK_FAR_MM, standoff_final_mm=LOCK_TRACK_LOCK_MM,
                        stop_on_center=True, **GRASP_STREAM_OVERRIDES)
        if mode == MODE_GRASP:
            return dict(common, standoff_far_mm=GRASP_TRACK_FAR_MM, standoff_final_mm=GRASP_LOCK_MM,
                        stop_on_center=True, **GRASP_STREAM_OVERRIDES, **GRASP_DIRECT_OVERRIDES)
        return dict(common, standoff_far_mm=float(self.distance_mm), standoff_final_mm=float(self.distance_mm),
                    stop_on_center=False, adapt_vmax=float(self.max_speed_deg_s), **HOLD_STREAM_OVERRIDES)

    @classmethod
    def for_mode(cls, mode, **values):
        """该模式的安全默认值（模式 A 8°/s 慢收近；模式 B 25°/s 自适应上限）。"""
        return cls(**dict(MODE_DEFAULTS.get(mode, {}), **values))

    def to_dict(self):
        return asdict(self)


TOL_PX = 2.0    # = track_servo.TRACK_DEFAULTS["tol_px"]（测试核对）
RANGES = {
    "distance_mm": (40.0, 150.0, "mm"),
    "stable_s": (0.3, 5.0, "s"),
    "deadband_px": (0.0, 2.0, "px"),
    "sensitivity": (0.3, 1.0, ""),
    "max_speed_deg_s": (5.0, 30.0, "°/s"),
    "lost_timeout_s": (1.0, 30.0, "s"),
    "duration_s": (5.0, 300.0, "s"),
}
LABELS = {"distance_mm": "保持距离", "stable_s": "稳定判定时间", "deadband_px": "误差死区",
          "sensitivity": "跟踪灵敏度", "max_speed_deg_s": "最大速度", "lost_timeout_s": "丢失超时",
          "duration_s": "时长"}


def settings_from(values, base=None):
    """界面 / 命令行的数值 → TrackSettings（只认已知字段；类型转换失败抛 ValueError）。"""
    base = base or TrackSettings()
    known = {k: v for k, v in dict(values).items() if k in TrackSettings.__dataclass_fields__}
    for key, value in list(known.items()):
        known[key] = str(value).upper() if key == "color" else float(value)
    return replace(base, **known)


def pause(port):
    port.write(PAUSE)


def resume(port):
    port.write(RESUME)


def _plan_safe_lift_j2(current, profile, board, target_clear_mm=25.0, max_lift_deg=15.0):
    """当前姿态贴近或略微侵入离纸余量时，规划一段纯 J2 向上单调抬离路径（逐 0.1° 校验不下降、不越限）。"""
    if not isinstance(profile, dict) or not profile.get("components"):
        return None
    from canmv import retreat_safety as rs

    q0 = [float(v) for v in current]
    try:
        r0 = rs.check_pose(q0, board, profile, 0.0)
    except ValueError:
        return None
    if any(tag.startswith("cube_sweep:") for tag in r0.get("reasons", ())):
        return None
    c0 = r0.get("minimum_tool_board_clearance_mm")
    if c0 is None or c0 < 0.0:
        return None
    if r0["safe"] and c0 >= target_clear_mm:
        return None
    j2_floor = rs.JOINT_MIN[1] + 2.5
    for step in range(1, int(max_lift_deg) + 1):
        cand = list(q0)
        cand[1] = q0[1] - float(step)
        if cand[1] < j2_floor:
            break
        n = max(1, int(round(step / 0.1)))
        prev_c, ok = c0, True
        for k in range(1, n + 1):
            q = list(q0)
            q[1] = q0[1] - float(step) * k / n
            try:
                rk = rs.check_pose(q, board, profile, 0.0)
            except ValueError:
                ok = False
                break
            ck = rk.get("minimum_tool_board_clearance_mm")
            if ck is None or ck < prev_c - 0.01 or any(
                    tag.startswith("cube_sweep:") for tag in rk.get("reasons", ())):
                ok = False
                break
            prev_c = ck
        if ok and rk["safe"] and prev_c >= target_clear_mm:
            return np.asarray(cand, float)
    return None


def _plan_recovery_to_start(current, start, profile, board, label):
    """直达检查未通过（如前次异常中止停在伸出/低位）时，规划严格单调抬离 + 全程扫掠校验的回起点路线。"""
    if not isinstance(profile, dict) or not profile.get("components"):
        return None
    from tools.grasp import auto_grasp as ag

    pos = np.asarray(current, float)
    start = np.asarray(start, float)
    steps = []
    lifted = _plan_safe_lift_j2(pos, profile, board)
    if lifted is not None:
        steps.append(("安全抬离桌面（恢复）", lifted))
        pos = lifted
    mid_a = np.asarray([pos[0]] + start[1:].tolist(), float)
    mid_b = np.asarray([start[0]] + pos[1:].tolist(), float)
    for route in ([start], [mid_a, start], [mid_b, start]):
        prev, ok = pos, True
        for goal in route:
            try:
                ag._validate_swept_path(prev, goal, profile, board, label)
            except ag.GraspPreflightError:
                ok = False
                break
            prev = goal
        if ok:
            for k, goal in enumerate(route):
                seg_label = label if k == len(route) - 1 else (label + "（第一段）")
                steps.append((seg_label, goal))
            return steps
    return None


def _is_backstop_sag(joints_deg, joint_min, joint_max):
    """判定是否为断电/未使能时受重力轻靠后方机械限位块的下垂姿态（仅 J2 轻越下限 <=8° 或 J3 轻越上限 <=6°，其余轴全在限位内）。"""
    if joints_deg is None:
        return False
    q = np.asarray(joints_deg, float)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        return False
    for idx in (0, 3, 4, 5):
        if q[idx] < joint_min[idx] or q[idx] > joint_max[idx]:
            return False
    if q[1] > joint_max[1] or q[2] < joint_min[2]:
        return False
    j2_sag = joint_min[1] - 8.0 <= q[1] < joint_min[1]
    j3_sag = joint_max[2] < q[2] <= joint_max[2] + 6.0
    return bool(j2_sag or j3_sag)


def move_to_start(runner, port, start, profile, board, label="移到主观察位（跟踪起点）", speed=None, settle=True):
    """当前不在起点就沿抓取同一套净空检查的路径移过去（10°/s 观察段速度），返回到位后的关节。

    settle=False：不再额外读三次确认静止，直接返回到位判定（连续 3 次反馈在容差内）的那次读数。
    给跟踪参数按起点算、不用这里返回值的调用方（模式 A）：普通视觉开着时每次读关节约 0.3～0.45 s，
    11-05 实测这三次读数是“到位 → 开始跟踪”约 1 s 空等的大头。"""
    from tools.grasp import auto_grasp as ag

    try:
        current = np.asarray(ag._stable_joints(port), float)
    except ag.GraspPreflightError as sag_err:
        joints = getattr(sag_err, "joints_deg", None)
        if not (isinstance(sag_err, ag.JointSagError) or _is_backstop_sag(joints, ag.JOINT_MIN, ag.JOINT_MAX)):
            raise
        # 仅当电机当前确实未使能（断电/失能靠后限位块下垂）时，先温和使能使各轴自动回弹归入限位内；
        # 若原本已使能仍超限，或使能后重读仍超限，则严格原样抛出（绝不绕过关节限位保护）
        was_enabled = bool(runner.value(
            "__import__('dummy_stream').read_state(__import__('dummy_controller').get_controller().robot_api()).enabled"))
        if was_enabled:
            raise
        runner.log.check("%s：检测到未使能下垂靠限位块，先自动使能使关节归入限位内..." % label)
        runner.arm()
        try:
            runner.value("__import__('dummy_controller').robot_enable(True)")
        finally:
            runner.lock()
        time.sleep(1.0)
        current = np.asarray(ag._stable_joints(port), float)
    start = np.asarray(start, float)
    if np.max(np.abs(current - start)) < .3:
        return current
    try:
        clearance = ag._board_clear_path(current, start, profile, board, 50)
    except ag.GraspPreflightError as direct_err:
        if not (isinstance(profile, dict) and profile.get("components")):
            raise
        runner.arm()
        try:
            runner.value("__import__('dummy_controller').robot_enable(True)")
            # 先使能再读实测角：直驱 J6 未使能或刚张爪时可能漂移数度，按使能后实测规划纯 J2 抬离
            current = np.asarray(ag._stable_joints(port), float)
            recovery = _plan_recovery_to_start(current, start, profile, board, label)
            if not recovery:
                raise direct_err
            runner.log.check("%s：当前在伸出/低位，已通过 %d 段安全抬离与扫掠校验，缓慢回主观察位" % (label, len(recovery)))
            prev = current
            arrived = None
            for seg_label, goal in recovery:
                delta = float(np.max(np.abs(goal - prev))) + 1.0
                arrived = runner.move(goal, speed or ag.OBSERVATION_MOTION_SPEED_DEG_S, seg_label,
                                      max_joint_delta_deg=max(delta, 20.0), max_j2_delta_deg=delta, max_j3_delta_deg=delta)
                prev = goal
        finally:
            runner.lock()
        if not settle and arrived is not None:
            return np.asarray(arrived, float)
        return np.asarray(ag._stable_joints(port), float)
    runner.log.check("%s，预测净空 %.1f mm" % (label, clearance))
    runner.arm()
    try:
        runner.value("__import__('dummy_controller').robot_enable(True)")
        arrived = runner.move(start, speed or ag.OBSERVATION_MOTION_SPEED_DEG_S, label, max_joint_delta_deg=110.0,
                              max_j2_delta_deg=140.0, max_j3_delta_deg=140.0)
    finally:
        runner.lock()
    if not settle and arrived is not None:
        return np.asarray(arrived, float)
    return np.asarray(ag._stable_joints(port), float)


def run_hold(port, settings, *, emit=print, on_event=None, on_stage=None, record_dir=None,
             measured_only=False):
    """模式 B 保持距离追踪一整轮（会动臂；夹爪只在开始时确认张开，全程不闭合）。返回记录 dict（也写到 record_dir）。

    前置：Dummy READY、无脱机动作、流式固件、夹爪张开（没张开先张开）→ 移到主观察位 → 跟踪前检查 →
    板端跟踪（Ctrl-C / 停止按钮 = KeyboardInterrupt → 板端减速停在原地）→ 沿已校验路线回主观察位。"""
    import json

    from tools.grasp import auto_grasp as ag
    from tools.servo import track_servo as ts
    from tools.servo.servo_hud import RELEASE_EXPRESSION
    from tools.upload_canmv_files import enter_friendly_repl, prepare_hot_deploy   # 安装版没有 tools 源码路径

    problems = settings.problems(MODE_HOLD)
    if problems:
        raise ag.GraspPreflightError("参数不合格：" + "；".join(problems))
    stage = on_stage or (lambda key: None)
    color = settings.color.upper()
    record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "mode": MODE_HOLD, "color": color, "status": "started",
              "settings": settings.to_dict(), "gripper_commands": 0, "events": []}
    ag.require_no_board_alignment_hold()
    profile = (ag.require_execution_evidence() if measured_only else ag.require_operator_override_evidence())
    runner = ag.GraspRunner(port, emit=emit)
    board = ts.load_board_transform()
    start = np.asarray(ag.BOARD_OBSERVATION_POSES[0], float)
    try:
        stage("PREPARE")
        enter_friendly_repl(port)
        if runner.value("__import__('dummy_controller').get_controller().state") != "READY":
            raise ag.GraspPreflightError("Dummy 未就绪")
        flags = runner.value("[x for x in __import__('os').listdir('/sdcard') if x in "
                             "('offline_motion_test.running','offline_motion_test.enable')]")
        if flags:
            raise ag.GraspPreflightError("脱机动作标志存在，禁止并发使用")
        # 不停视觉：跟踪直接借用运行中的相机（0.2 s）。10-24 实测停了视觉再由跟踪自己开相机要 1.6 s、关 1.1 s
        prepare_hot_deploy(port, stop_vision=False)
        grip = runner.value("__import__('local_gripper').status()")
        record["gripper_status"] = grip
        if grip.get("last_cli_pulse_us") != 2000 or not grip.get("pwm_active"):
            emit("夹爪未张开（%s）：先张开到 2000 µs，追踪全程不闭合" % grip.get("state"))
            runner.arm()
            try:
                opened = runner.value("__import__('local_gripper').set_pulse_us(2000)")
            finally:
                runner.lock()
            record["gripper_commands"] = 1
            if opened.get("last_cli_pulse_us") != 2000 or not opened.get("pwm_active"):
                raise ag.GraspPreflightError("夹爪 2000 µs 张开未确认")
            time.sleep(ag.GRIP_OPEN_SETTLE_S)
        stage("MOVE_START")
        current = move_to_start(runner, port, start, profile, board)
        stage("CHECK")
        p, _, problems = ts.session_params(runner, current.tolist(), color, board=board, profile=profile,
                                           record=record, speed=settings.max_speed_deg_s, emit=emit,
                                           **settings.board_overrides(MODE_HOLD))
        record.update(params={k: v for k, v in p.items() if k != "profile"}, problems=problems)
        if problems:
            raise ag.GraspPreflightError("追踪前检查未通过，未动臂：" + "；".join(problems))
        emit("开始保持距离追踪：%s 方块，距离 %.0f mm，最长 %.0f s；停止后回主观察位" %
             (color, settings.distance_mm, settings.duration_s))
        stage("TRACK")

        def event(ev):
            record["events"].append(ev)
            if on_event is not None:
                on_event(ev)

        runner.mark("track_start")        # 时间线（与抓取记录同口径）：汇总脚本据此算“到起点 → 进入跟踪”的等待
        try:
            record["result"] = ts.run_board_tracking(port, p, color, settings.max_speed_deg_s, on_event=event,
                                                     emit=emit)
        finally:
            runner.mark("track_done")
        stage("RETURN")
        record["after_joints"], record["return_route"] = ts.return_to_start(runner, port, p, start, profile, board)
        record["status"] = "completed"
        return record
    except BaseException as error:
        record.update(status="cancelled" if isinstance(error, KeyboardInterrupt) else "aborted",
                      error="%s: %s" % (type(error).__name__, error))
        try:
            runner.lock()
        except Exception:
            pass
        raise
    finally:
        try:
            runner.value(RELEASE_EXPRESSION)
        except Exception:
            pass
        record["motion_commands_sent"] = runner.motion_count
        record["timeline_s"] = runner.timeline_s
        out = ts.OUT if record_dir is None else record_dir
        out.mkdir(parents=True, exist_ok=True)
        path = out / ("hold_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        path.write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        record["record_path"] = str(path)
        emit("记录：%s" % path)


HOLD_STAGES = (("PREPARE", "前置检查"), ("MOVE_START", "移到主观察位"), ("CHECK", "追踪前检查"),
               ("TRACK", "保持距离追踪"), ("RETURN", "回主观察位"))


def _parser():
    import argparse

    parser = argparse.ArgumentParser(description="视觉伺服双模式：grasp = 模式 A 视觉伺服抓取，hold = 模式 B 保持距离追踪")
    parser.add_argument("mode", choices=("check", MODE_GRASP, MODE_HOLD))
    parser.add_argument("--port", default="COM11")
    defaults = TrackSettings()
    parser.add_argument("--color", default=defaults.color)
    parser.add_argument("--distance", type=float, default=defaults.distance_mm, help="模式 B 保持距离 mm")
    parser.add_argument("--stable", type=float, default=defaults.stable_s, help="稳定判定时间 s")
    parser.add_argument("--deadband", type=float, default=defaults.deadband_px, help="误差死区 px")
    parser.add_argument("--sensitivity", type=float, default=defaults.sensitivity, help="跟踪灵敏度（板端增益）")
    parser.add_argument("--speed", type=float, default=defaults.max_speed_deg_s, help="最大关节速度 °/s")
    parser.add_argument("--lost", type=float, default=defaults.lost_timeout_s, help="丢失超时 s")
    parser.add_argument("--duration", type=float, default=defaults.duration_s, help="追踪 / 等待对准最长时间 s")
    parser.add_argument("--place", default=None, help="模式 A 放置位置：原位 / 格号 0～29 / 纸面 \"x y\" mm")
    parser.add_argument("--via-lock", action="store_true",
                        help="模式 A 用旧流程：对准到 70 mm 后锁定、规划、斜向接近（默认直接跟踪到夹取位）")
    parser.add_argument("--execute", default=None, help="会动臂：须为 I_UNDERSTAND_MOTION")
    return parser


def main(argv=None):
    import sys

    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    args = _parser().parse_args(argv)
    settings = TrackSettings(color=args.color.upper(), distance_mm=args.distance, stable_s=args.stable,
                             deadband_px=args.deadband, sensitivity=args.sensitivity, max_speed_deg_s=args.speed,
                             lost_timeout_s=args.lost, duration_s=args.duration)
    mode = MODE_HOLD if args.mode == "check" else args.mode
    problems = settings.problems(mode)
    if args.mode == "check" or problems:
        print("参数：%s" % settings.to_dict())
        print("板端覆盖（模式 %s）：%s" % (MODE_LABELS[mode], settings.board_overrides(mode)))
        print("检查：%s" % ("通过" if not problems else "；".join(problems)))
        return 0 if not problems else 2
    if args.execute != "I_UNDERSTAND_MOTION":
        print("会动臂：确认工作区无人、能随时按急停后加 --execute I_UNDERSTAND_MOTION")
        return 2
    if args.mode == MODE_GRASP:
        from tools.grasp import auto_grasp as ag
        from workbench.poses import place_position_xy

        if args.place is None:
            print("模式 A 须给放置位置 --place（格号或 \"x y\"）")
            return 2
        at_source = args.place.strip() in PLACE_AT_SOURCE
        place = None if at_source else ag.place_joints_for_board_xy(place_position_xy(args.place))
        record = ag.run(args.port, settings.color, execute=True, operator_override=True,
                        place_joints_deg=place, place_at_source=at_source,
                        acquire="track" if args.via_lock else "servo", track_settings=settings)
        print("结果：%s" % record.get("result", record.get("status")))
        return 0
    import serial
    from upload_canmv_files import BAUDRATE

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.2, write_timeout=60)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    try:
        record = run_hold(port, settings)
    finally:
        port.close()
    print("结束：%s" % record.get("status"))
    return 0


if __name__ == "__main__":
    import pathlib
    import sys

    _root = pathlib.Path(__file__).resolve().parents[2]
    for _path in (_root, _root / "tools"):
        if str(_path) not in sys.path:
            sys.path.insert(0, str(_path))
    sys.exit(main())
