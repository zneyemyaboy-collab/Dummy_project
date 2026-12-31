#!/usr/bin/env python3
"""双视角模仿学习数据采集器：102-LD 主动臂 + Dummy 从动臂 + cam_top (USB) + cam_wrist (Wi-Fi)。

安全演练（不动真机，先熟悉界面与双相机画面）：
    python tools/imitation/record.py --task pick_blue_cube

真机遥操作录制（显式授权运动，全程走 tele_stream 板端安全裁决）：
    python tools/imitation/record.py --task pick_blue_cube --execute I_UNDERSTAND_MOTION

启动后自动在 http://127.0.0.1:8766/ 打开双相机实时监控与录制控制台：
- 并排显示 cam_top（全局）与 cam_wrist（腕部）15 FPS 实时画面；
- 网页一键或终端按键控制：开始录制 Episode / 结束并保存 / 丢弃重录 / 打包上传 zip / 安全退出。
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional

import numpy as np
import serial

_ROOT = Path(__file__).resolve().parents[2]
for _p in (_ROOT, _ROOT / "tools"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from tools.imitation.config import (
    CAMERA_NAMES,
    DEFAULT_DATASETS_DIR,
    DEFAULT_FPS,
    DEFAULT_WRIST_SKIP, DUAL_WRIST_SKIP,
    detect_hardware_ports,
    ensure_workbench_sdk_on_path,
)
from tools.imitation.cameras import DualCameraHub
from tools.imitation import pairing
from tools.imitation.dataset_io import RecordedStep, list_episodes, pack_dataset_zip, save_episode


MAX_RECORD_FRAME_AGE_MS = 1000.0
MAX_START_FRAME_AGE_MS = 1500.0

DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>Dummy 模仿学习双视角录制台 (cam_top + cam_wrist)</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0d1117; color: #e6edf3; font-family: "Microsoft YaHei UI", system-ui, sans-serif; display: flex; flex-direction: column; height: 100vh; }
  header { background: #161b22; border-bottom: 1px solid #30363d; padding: 10px 18px; display: flex; align-items: center; justify-content: space-between; gap: 12px; flex-wrap: wrap; }
  .badge { padding: 4px 10px; border-radius: 999px; font-size: 12px; font-weight: 700; }
  .badge.idle { background: #21262d; color: #8b949e; border: 1px solid #30363d; }
  .badge.rec { background: #6e1a22; color: #ff7b72; border: 1px solid #f85149; animation: pulse 1.1s infinite; }
  .badge.dry { background: #1c2f4a; color: #79c0ff; border: 1px solid #388bfd; }
  @keyframes pulse { 0%,100% { opacity: 1; } 50% { opacity: 0.55; } }
  .btns { display: flex; gap: 8px; flex-wrap: wrap; }
  button { background: #21262d; color: #e6edf3; border: 1px solid #30363d; border-radius: 6px; padding: 7px 14px; cursor: pointer; font-size: 13px; font-weight: 600; }
  button:hover { background: #30363d; }
  button.primary { background: #238636; border-color: #2ea043; }
  button.primary:hover { background: #2ea043; }
  button.warn { background: #9e6a03; border-color: #d29922; }
  button.danger { background: #8e1e26; border-color: #f85149; }
  main { flex: 1; display: grid; grid-template-columns: 1fr 1fr; gap: 12px; padding: 12px; min-height: 0; }
  .cam-card { background: #161b22; border: 1px solid #30363d; border-radius: 8px; display: flex; flex-direction: column; overflow: hidden; min-height: 0; }
  .cam-hdr { padding: 8px 12px; font-size: 13px; display: flex; justify-content: space-between; border-bottom: 1px solid #21262d; }
  .cam-view { flex: 1; background: #000; display: flex; align-items: center; justify-content: center; min-height: 0; }
  .cam-view img { max-width: 100%; max-height: 100%; object-fit: contain; }
  footer { background: #161b22; border-top: 1px solid #30363d; padding: 8px 18px; font-family: Consolas, monospace; font-size: 12px; color: #8b949e; display: flex; justify-content: space-between; gap: 12px; flex-wrap: wrap; }
  #alertBar { display: none; background: #6e1a22; border-bottom: 1px solid #f85149; color: #ffdcd7; padding: 8px 18px; font-size: 13px; font-weight: 600; text-align: center; }
  .meta-stale { color: #ff7b72 !important; font-weight: 700; }
  #toast { position: fixed; bottom: 48px; left: 50%; transform: translateX(-50%); background: rgba(22,27,34,0.95); border: 1px solid #3fb950; color: #7ee787; padding: 8px 16px; border-radius: 6px; font-size: 13px; display: none; }
</style>
</head>
<body>
<div id="alertBar"></div>
<header>
  <div style="display:flex;align-items:center;gap:10px;">
    <strong>Dummy 模仿学习录制台</strong>
    <span class="badge dry" id="modeBadge">初始化...</span>
    <span class="badge idle" id="recBadge">待机</span>
    <span id="epCount" style="font-size:13px;color:#7ee787;">已保存 0 条</span>
  </div>
  <div class="btns">
    <button class="primary" onclick="act('/api/start')">开始录制 (R)</button>
    <button class="warn" onclick="act('/api/save')">结束并保存 (S)</button>
    <button onclick="act('/api/discard')">丢弃本条 (D)</button>
    <button onclick="act('/api/pack')">打包上传 ZIP</button>
    <button class="danger" onclick="act('/api/quit')">安全退出</button>
  </div>
</header>
<main>
  <div class="cam-card">
    <div class="cam-hdr"><strong>cam_top（全局俯视 / USB COM15）</strong><span id="topMeta">--</span></div>
    <div class="cam-view"><img id="img_cam_top" src="/mjpg/cam_top" alt="cam_top"></div>
  </div>
  <div class="cam-card">
    <div class="cam-hdr"><strong>cam_wrist（腕部特写 / Wi-Fi）</strong><span id="wristMeta">--</span></div>
    <div class="cam-view"><img id="img_cam_wrist" src="/mjpg/cam_wrist" alt="cam_wrist"></div>
  </div>
</main>
<footer>
  <div id="armState">机械臂状态: --</div>
  <div id="actionState">主动臂目标: --</div>
</footer>
<div id="toast"></div>
<script>
let pollFails = 0;
let wasOffline = false;
const camWasStale = { cam_top: false, cam_wrist: false };
const camLastReload = { cam_top: 0, cam_wrist: 0 };

function reloadStream(cam) {
  const now = Date.now();
  if (now - camLastReload[cam] < 2500) return;
  camLastReload[cam] = now;
  const img = document.getElementById('img_' + cam);
  if (img) img.src = '/mjpg/' + cam + '?t=' + now;
}
function toast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.style.display = 'block';
  setTimeout(() => el.style.display = 'none', 2600);
}
async function act(url) {
  try {
    const r = await fetch(url, {method: 'POST'});
    const j = await r.json();
    toast(j.msg || (j.ok ? '操作成功' : '操作失败'));
    poll();
  } catch (e) {
    toast('后台服务已断开，请先重启 record.py');
  }
}
document.addEventListener('keydown', (e) => {
  if (e.key === 'r' || e.key === 'R') act('/api/start');
  else if (e.key === 's' || e.key === 'S') act('/api/save');
  else if (e.key === 'd' || e.key === 'D') act('/api/discard');
});
function renderCamMeta(cam, info, elId, alerts) {
  const el = document.getElementById(elId);
  if (!info || info.enabled === false) {
    el.className = '';
    el.textContent = '未启用';
    return;
  }
  const stale = (info.age_ms < 0 || info.age_ms > 1500);
  if (stale) {
    camWasStale[cam] = true;
    el.className = 'meta-stale';
    const ageTxt = info.age_ms < 0 ? '无帧' : `${(info.age_ms / 1000).toFixed(1)}s 无新帧`;
    el.textContent = `⚠ 画面冻结 (${ageTxt})，自动重连中...`;
    alerts.push(`相机 ${cam} 画面已停止更新（${ageTxt}），后台正在自动重启恢复`);
  } else {
    if (camWasStale[cam]) {
      camWasStale[cam] = false;
      reloadStream(cam);
    }
    el.className = '';
    const rc = info.reconnects ? ` | 重连${info.reconnects}次` : '';
    el.textContent = `${info.fps} FPS | 帧龄 ${info.age_ms}ms | ${(info.bytes/1024).toFixed(1)}KB${rc}`;
  }
}
async function poll() {
  const ab = document.getElementById('alertBar');
  try {
    const r = await fetch('/api/status', {cache: 'no-store'});
    if (!r.ok) throw new Error('HTTP ' + r.status);
    const s = await r.json();
    pollFails = 0;
    if (wasOffline) {
      wasOffline = false;
      reloadStream('cam_top');
      reloadStream('cam_wrist');
    }
    const mb = document.getElementById('modeBadge');
    mb.className = 'badge dry';
    mb.textContent = s.dry_run ? '安全演练 (不动臂)' : ('真机跟随: ' + s.tele_status);
    const rb = document.getElementById('recBadge');
    rb.className = 'badge ' + (s.recording ? 'rec' : 'idle');
    rb.textContent = s.recording ? (`● 录制中 ${s.cur_steps} 帧 (${s.cur_sec.toFixed(1)}s)`) : '待机';
    document.getElementById('epCount').textContent = `任务: ${s.task} | 已保存 ${s.saved_episodes} 条`;
    const alerts = [];
    const pair = s.cameras.pair;
    if (pair && s.cameras.cam_top.enabled && s.cameras.cam_wrist.enabled) {
      const msg = pair.skew_ms == null ? '暂未完成校时配对' : ('发送时差 ' + pair.skew_ms.toFixed(1) + ' ms');
      document.getElementById('epCount').textContent += ' · ' + msg;
    }
    renderCamMeta('cam_top', s.cameras.cam_top, 'topMeta', alerts);
    renderCamMeta('cam_wrist', s.cameras.cam_wrist, 'wristMeta', alerts);
    if (s.stale_skips > 0 && s.recording) {
      alerts.push(`本次已跳过 ${s.stale_skips} 次缺帧、重复或超时的图像采样`);
    }
    if (alerts.length > 0) {
      ab.textContent = '⚠ ' + alerts.join('；');
      ab.style.display = 'block';
    } else {
      ab.style.display = 'none';
    }
    document.getElementById('armState').textContent = '实测状态: ' + s.obs_str;
    document.getElementById('actionState').textContent = '目标动作: ' + s.act_str;
  } catch (e) {
    pollFails += 1;
    if (pollFails >= 2) {
      wasOffline = true;
      const mb = document.getElementById('modeBadge');
      mb.className = 'badge rec';
      mb.textContent = '● 服务已断开';
      ab.textContent = '⚠ 后台录制服务已断开（画面定格在退出前最后一帧）—— 请重新启动 record.py 后页面将自动恢复';
      ab.style.display = 'block';
    }
  }
}
setInterval(poll, 300);
poll();
</script>
</body>
</html>
"""


def recording_leader_config(ld, args):
    """单独加载示教夹爪映射，兼容 1.2.9 工作台；不修改其运动或配置。"""
    class Mapping(ld.LeaderConfig):
        def gripper_open(self, servo_deg):
            angle = (self.gripper_sign * float(servo_deg) - self.gripper_offset_deg) * self.gripper_gain
            return min(1., max(0., angle / ld.GRIPPER_FULL_DEG))

    cfg = Mapping.load()
    path = ld.CONFIG_PATH
    data = json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}
    for key, default in (("gripper_gain", ld.GRIPPER_GAIN), ("gripper_offset_deg", 0.)):
        override = getattr(args, key, None)
        value = float(data.get(key, default) if override is None else override)
        if not np.isfinite(value) or (key == "gripper_gain" and value <= 0):
            raise ValueError("夹爪映射参数无效")
        setattr(cfg, key, value)
    return cfg


class ImitationRecorder:
    def __init__(self, args: argparse.Namespace):
        ensure_workbench_sdk_on_path()
        self.args = args
        self.task = args.task
        self.dataset_dir = Path(args.dataset_dir) / self.task
        self.fps = int(args.fps)
        self.dry_run = (args.execute != "I_UNDERSTAND_MOTION")
        self.ports = detect_hardware_ports()

        self.cameras = tuple(args.cameras.split(",")) if args.cameras else CAMERA_NAMES
        self.hub = DualCameraHub(
            top_data_port=args.top_port or self.ports.cam_top_otg,
            top_ctrl_port=args.top_ctrl_port or self.ports.cam_top_ctrl,
            wrist_repl_port=args.wrist_port or self.ports.cam_wrist_repl,
            wrist_ip=args.wrist_ip or None,
            enable_top=("cam_top" in self.cameras),
            enable_wrist=("cam_wrist" in self.cameras),
            wrist_skip=getattr(args, "wrist_skip", None) or (DUAL_WRIST_SKIP if self.dry_run else DEFAULT_WRIST_SKIP),
        )

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._recording = False
        self._steps: list[RecordedStep] = []
        self._rec_start_m = 0.0
        self._stale_skips = 0
        self._last_stale_warn_m = 0.0

        self._latest_obs = np.zeros(7, dtype=np.float32)
        self._latest_act = np.zeros(7, dtype=np.float32)
        self._latest_grip_cmd = 1.0
        self._tele_mode = "DRY" if self.dry_run else "INIT"
        self._tele_status = "安全演练" if self.dry_run else "准备中"

        self._leader = None
        self._mapper = None
        self._channel = None
        self._tele_port = None
        self._tele_thread = None
        self._http_server = None

    def start_all(self) -> None:
        from workbench import leader as ld
        from tools.servo import tele_stream as tl, track_servo as ts

        print(f"=== 模仿学习录制台启动 | 任务: {self.task} | 模式: {'安全演练' if self.dry_run else '真机遥操作'} ===")
        print(f"检测到串口：{self.ports}")
        t_boot = time.monotonic()

        # 1. 先异步启动 102-LD 主动臂（COM17），使其与双相机（COM11/Wi-Fi + COM15/USB OTG）三路完全并行初始化
        if self.args.sim_leader:
            self._leader = ld.SimulatedLeader()
            print("主动臂：使用模拟主动臂 (--sim-leader)")
        else:
            leader_port = self.args.leader_port or self.ports.leader_arm
            if not leader_port:
                raise RuntimeError("未检测到 102-LD 主动臂串口（CH340），请插入或使用 --sim-leader 演练")
            self._leader = ld.LeaderReader(leader_port)
            print(f"主动臂：连接 102-LD ({leader_port})")
        self._leader.start()

        # 2. 双相机并行启动（热复用时 cam_wrist ~0.15s + cam_top ~1.2s，COM11 启动完立即释放给 tele_stream）
        cam_info = self.hub.start()
        print(f"双相机就绪：{cam_info}（耗时 {time.monotonic() - t_boot:.2f}s）")

        t_w = time.monotonic()
        while self._leader.latest() is None and time.monotonic() - t_w < 3.0:
            time.sleep(0.02)
        sample0 = self._leader.latest()
        if sample0 is None:
            raise RuntimeError(f"102-LD 主动臂无读数：{self._leader.error}")

        board = ts.load_board_transform()
        leader_cfg = recording_leader_config(ld, self.args)
        full_span = ld.GRIPPER_FULL_DEG / max(0.1, leader_cfg.gripper_gain)
        print(
            f"夹爪映射：gain={leader_cfg.gripper_gain:.2f}, offset={leader_cfg.gripper_offset_deg:.1f}° "
            f"（手柄 {leader_cfg.gripper_offset_deg:.1f}° → {leader_cfg.gripper_offset_deg + full_span:.1f}° 满开）"
        )
        self._mapper = ld.JointMapper(
            leader_cfg,
            board_mm=board,
            clearance_mm=float(self.args.min_height_mm),
        )
        self._mapper.engage(sample0.servo_deg, ld.FOLLOW_START_DEG, time.monotonic())
        self._latest_obs[:6] = np.asarray(ld.FOLLOW_START_DEG, dtype=np.float32)
        self._latest_obs[6] = 1.0

        # 3. 真机模式下，拉起 tele_stream.run_session（与工作台完全一致的映射与板端安全裁决）
        if not self.dry_run:
            wrist_port = self.args.wrist_port or self.ports.cam_wrist_repl
            if not wrist_port:
                raise RuntimeError("未检测到 cam_wrist / Dummy 主控串口 (COM11)")
            settings = tl.TeleSettings(
                max_speed_deg_s=float(self.args.max_speed),
                max_acc_deg_s2=float(self.args.max_acc),
                sync_speed_deg_s=18.0,
                min_height_mm=float(self.args.min_height_mm),
                duration_s=float(self.args.duration_s),
                gripper=True,
            )
            params_preview = tl.tele_params([0.0] * 6, board, None, settings)
            self._mapper.height_fn = tl.grip_height_fn(params_preview)
            self._mapper.clearance_mm = settings.lift_mm()

            self._channel = tl.TeleChannel()
            self._tele_port = serial.Serial(port=None, baudrate=115200, timeout=0.2, write_timeout=2.0)
            self._tele_port.dtr = False
            self._tele_port.rts = False
            self._tele_port.port = wrist_port
            self._tele_port.open()

            def _on_ev(ev: dict) -> None:
                self._tele_mode = str(ev.get("s", "?"))
                self._tele_status = self._channel.status()
                q10 = ev.get("q")
                if q10 and len(q10) == 6:
                    with self._lock:
                        self._latest_obs[:6] = np.array([v / 10.0 for v in q10], dtype=np.float32)
                        self._latest_obs[6] = float(self._latest_grip_cmd)

            def _tele_worker() -> None:
                recoveries = 0
                while not self._stop.is_set():
                    try:
                        tl.run_session(self._tele_port, settings, self._channel, emit=print, on_event=_on_ev)
                        break
                    except Exception as exc:
                        msg = str(exc)
                        # 仅对“故障码 1（指令超时）”做安全自动续连（主控已安全减速停稳，零碰撞/零越界）；
                        # 其他任何故障码（碰撞、超限、断电等）一律立即中止绝不自动重试
                        if ("故障码 1" in msg) and not self._stop.is_set() and recoveries < 10:
                            recoveries += 1
                            with self._lock:
                                was_rec = self._recording
                                self._recording = False
                                self._steps = []
                            note = "（已自动丢弃中断中的未完成录制）" if was_rec else ""
                            self._tele_mode = "R"
                            self._tele_status = f"偶发指令超时，正在自动恢复跟随 ({recoveries}/10)..."
                            print(f"[TELE] 检测到偶发指令超时（故障码 1）{note}，1.5s 后自动恢复跟随 ({recoveries}/10)...")
                            if self._stop.wait(1.5):
                                break
                            self._channel = tl.TeleChannel()
                            continue
                        self._tele_status = f"跟随异常：{exc}"
                        print(f"[TELE] 异常：{exc}")
                        break
                self._tele_mode = "E"

            self._tele_thread = threading.Thread(target=_tele_worker, daemon=True, name="tele_session")
            self._tele_thread.start()

        # 4. 独立高频遥操作发帧线程（与工作台一致 40~60 Hz）+ 独立 15 Hz 录制采样线程
        threading.Thread(target=self._tele_send_loop, daemon=True, name="tele_send").start()
        threading.Thread(target=self._record_loop, daemon=True, name="rec_loop").start()

        # 5. 启动本地 Web 控制台
        self._http_server = ThreadingHTTPServer(("127.0.0.1", int(self.args.http_port)), self._make_handler())
        print(f"\n>>> 双相机录制控制台已启动：http://127.0.0.1:{self.args.http_port}/ <<<")
        print("快捷键（网页内）：R=开始录制 | S=结束保存 | D=丢弃本条 | 或点右上角按钮安全退出")

    def _tele_send_loop(self) -> None:
        """与 DummyK230Studio 一致的高频跟随线程：每来一帧 102-LD 新读数立刻映射并 1:1 直通下发。"""
        seen = None
        while not self._stop.is_set():
            sample = self._leader.latest() if self._leader else None
            if sample is None or sample.time == seen:
                self._stop.wait(0.003)
                continue
            seen = sample.time
            if self._mapper is not None:
                res = self._mapper.update(sample.servo_deg, sample.time)
                grip = self._mapper.config.gripper_open(sample.gripper_deg)
                if res.joints is not None:
                    act = np.array(list(res.joints) + [grip], dtype=np.float32)
                    with self._lock:
                        self._latest_act = act
                        self._latest_grip_cmd = float(grip)
                        if self.dry_run:
                            self._latest_obs = act.copy()
                    if self._channel is not None and self._channel.ready and not self._channel.closed:
                        self._channel.send(res.joints, int(round(grip * 1000.0)))

    def _capture_step_if_fresh(self, obs_copy: np.ndarray, act_copy: np.ndarray,
                               now_m: Optional[float] = None, *, frames=None) -> Optional[RecordedStep]:
        """仅当所有已启用相机都有新鲜帧（<= MAX_RECORD_FRAME_AGE_MS）时构造录制步，严禁把冻结画面写进数据集。"""
        top_f, wrist_f = self.hub.snapshot_pair() if frames is None else frames
        imgs, ages, seqs, stamps = {}, {}, {}, {}
        now_m = time.monotonic() if now_m is None else now_m
        stale_cam = None
        stale_age = -1.0
        for cam, f in (("cam_top", top_f), ("cam_wrist", wrist_f)):
            if cam not in self.cameras:
                continue
            if f is None:
                stale_cam, stale_age = cam, -1.0
                break
            age_ms = pairing.age_ms(f) if f.sent_ns is not None else (now_m-f.mono_time)*1000.
            if age_ms > MAX_RECORD_FRAME_AGE_MS:
                stale_cam, stale_age = cam, age_ms
                break
            imgs[cam] = f.jpeg
            ages[cam] = age_ms
            seqs[cam] = f.seq
            if f.sent_ns is not None:
                stamps[cam] = f.sent_ns
        if stale_cam is not None:
            self._stale_skips += 1
            if now_m - self._last_stale_warn_m >= 2.0:
                self._last_stale_warn_m = now_m
                age_txt = "无帧" if stale_age < 0 else f"{stale_age:.0f}ms"
                print(f"[REC] {stale_cam} 暂无合格新帧（{age_txt}），跳过本次采样")
            return None
        return RecordedStep(
            timestamp=time.time(),
            obs_state=obs_copy,
            action=act_copy,
            images=imgs,
            ages_ms=ages,
            sequences=seqs,
            sent_ns=stamps,
        )

    def _record_loop(self) -> None:
        """固定 15 Hz 同步落盘循环，与高频遥操作完全解耦。"""
        dt = 1.0 / self.fps
        next_tick = time.perf_counter()
        previous = None
        while not self._stop.is_set():
            with self._lock:
                is_rec = self._recording
                episode = self._rec_start_m

            if is_rec:
                frames = self.hub.fresh_pair(previous, timeout_ms=min(25, dt*400))
                with self._lock:
                    obs_copy = self._latest_obs.copy()
                    act_copy = self._latest_act.copy()
                step = self._capture_step_if_fresh(obs_copy, act_copy, frames=frames)
                if step is not None:
                    with self._lock:
                        if self._recording and episode == self._rec_start_m:
                            self._steps.append(step)
                            if frames[0] and frames[1]:
                                previous = (frames[0].seq, frames[1].seq)
            else:
                previous = None

            next_tick += dt
            sleep_s = next_tick - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_tick = time.perf_counter()

    def cmd_start_episode(self) -> tuple[bool, str]:
        if not self.dry_run and self._tele_mode != "F":
            return False, f"请等真机进入“跟随中”状态后再录（当前：{self._tele_status}）"
        top_f, wrist_f = self.hub.snapshot_pair()
        now_m = time.monotonic()
        for cam, f in (("cam_top", top_f), ("cam_wrist", wrist_f)):
            if cam not in self.cameras:
                continue
            if f is None:
                return False, f"相机 {cam} 尚未收到画面，请等待自动重连后再开始录制"
            age_ms = (now_m - f.mono_time) * 1000.0
            if age_ms > MAX_START_FRAME_AGE_MS:
                return False, f"相机 {cam} 画面已冻结（{age_ms / 1000.0:.1f}s 无新帧），请等待自动恢复后再录"
        with self._lock:
            if self._recording:
                return False, "当前已在录制中"
            self._steps = []
            self._stale_skips = 0
            self._rec_start_m = time.monotonic()
            self._recording = True
        return True, "开始录制新 Episode！"

    def cmd_save_episode(self) -> tuple[bool, str]:
        with self._lock:
            if not self._recording:
                return False, "当前未在录制"
            self._recording = False
            steps = list(self._steps)
            self._steps = []
        if len(steps) < 5:
            return False, f"帧数过少（{len(steps)} 帧），已自动忽略"
        ep_dir = save_episode(self.dataset_dir, self.task, steps, fps=self.fps, cameras=self.cameras)
        n_total = len(list_episodes(self.dataset_dir))
        msg = f"已保存 {ep_dir.name}（{len(steps)} 帧），当前共 {n_total} 条演示"
        print("[REC]", msg)
        return True, msg

    def cmd_discard_episode(self) -> tuple[bool, str]:
        with self._lock:
            was = self._recording
            n = len(self._steps)
            self._recording = False
            self._steps = []
        return True, f"已丢弃当前录制（{n} 帧）" if was or n else "当前没有待丢弃的录制"

    def cmd_pack_zip(self) -> tuple[bool, str]:
        eps = list_episodes(self.dataset_dir)
        if not eps:
            return False, "还没有已保存的 Episode，无法打包"
        out_zip = pack_dataset_zip(self.dataset_dir)
        mb = out_zip.stat().st_size / (1024 * 1024)
        msg = f"已打包 {len(eps)} 条数据 -> {out_zip.name} ({mb:.1f} MB)"
        print("[PACK]", msg)
        return True, msg

    def status_dict(self) -> dict:
        with self._lock:
            rec = self._recording
            cur_steps = len(self._steps)
            cur_sec = (time.monotonic() - self._rec_start_m) if rec else 0.0
            obs = self._latest_obs.tolist()
            act = self._latest_act.tolist()
        return {
            "task": self.task,
            "dry_run": self.dry_run,
            "tele_mode": self._tele_mode,
            "tele_status": self._tele_status,
            "recording": rec,
            "cur_steps": cur_steps,
            "cur_sec": cur_sec,
            "stale_skips": self._stale_skips,
            "saved_episodes": len(list_episodes(self.dataset_dir)),
            "cameras": self.hub.status(),
            "obs_str": ", ".join(f"{v:.1f}" for v in obs[:6]) + f" | 爪 {obs[6]:.2f}",
            "act_str": ", ".join(f"{v:.1f}" for v in act[:6]) + f" | 爪 {act[6]:.2f}",
        }

    def shutdown(self, *, start_failed=False) -> None:
        self._stop.set()
        if self._channel is not None:
            self._channel.stop(return_home=not start_failed)
        if self._tele_thread is not None:
            self._tele_thread.join(timeout=25.0)
        if self._tele_port is not None:
            try:
                self._tele_port.close()
            except Exception:
                pass
        if self._leader is not None:
            self._leader.stop()
        # 仅释放自己启动的相机会话。
        self.hub.stop(stop_wrist_board=False)
        print("录制台已安全退出并释放全部串口与相机。")

    def _make_handler(self):
        rec = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def _json(self, obj: dict):
                b = json.dumps(obj, ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)

            def do_GET(self):
                if self.path in ("/", "/index.html"):
                    b = DASHBOARD_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(b)))
                    self.end_headers()
                    self.wfile.write(b)
                elif self.path == "/api/status":
                    self._json(rec.status_dict())
                elif self.path.split("?", 1)[0] in ("/mjpg/cam_top", "/mjpg/cam_wrist"):
                    cam = self.path.split("?", 1)[0].split("/")[-1]
                    self.send_response(200)
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    last_seq = -1
                    try:
                        while not rec._stop.is_set():
                            top_f, wrist_f = rec.hub.snapshot_pair()
                            f = top_f if cam == "cam_top" else wrist_f
                            if f is not None and f.seq != last_seq:
                                last_seq = f.seq
                                part = (
                                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                    + str(len(f.jpeg)).encode() + b"\r\n\r\n" + f.jpeg + b"\r\n"
                                )
                                self.wfile.write(part)
                                self.wfile.flush()
                            else:
                                time.sleep(0.02)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                else:
                    self.send_error(404)

            def do_POST(self):
                if self.path == "/api/start":
                    ok, msg = rec.cmd_start_episode()
                    self._json({"ok": ok, "msg": msg})
                elif self.path == "/api/save":
                    ok, msg = rec.cmd_save_episode()
                    self._json({"ok": ok, "msg": msg})
                elif self.path == "/api/discard":
                    ok, msg = rec.cmd_discard_episode()
                    self._json({"ok": ok, "msg": msg})
                elif self.path == "/api/pack":
                    ok, msg = rec.cmd_pack_zip()
                    self._json({"ok": ok, "msg": msg})
                elif self.path == "/api/quit":
                    self._json({"ok": True, "msg": "正在安全停止并释放串口..."})
                    threading.Thread(target=rec._http_server.shutdown, daemon=True).start()
                else:
                    self.send_error(404)

        return Handler

    def serve(self) -> None:
        try:
            self._http_server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            self._http_server.server_close()
            self.shutdown()


def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="双视角模仿学习同步录制台")
    p.add_argument("--task", default="pick_blue_cube", help="任务名称（决定保存子目录）")
    p.add_argument("--dataset-dir", default=str(DEFAULT_DATASETS_DIR))
    p.add_argument("--cameras", default="cam_top",
                   help="参与录制的相机（默认 cam_top 最稳不抢主控资源；可设 cam_top,cam_wrist）")
    p.add_argument("--fps", type=int, default=DEFAULT_FPS)
    p.add_argument("--wrist-skip", type=int, choices=(1,2,3), default=None,
                   help="腕部每 N 帧送一帧。纯采集默认 1，与真实遥操作共板时保留原值 3。")
    p.add_argument("--http-port", type=int, default=8766)
    p.add_argument("--execute", default="", help="传入 I_UNDERSTAND_MOTION 启动真机跟随，默认安全演练不动臂")
    p.add_argument("--sim-leader", action="store_true", help="无主动臂时用模拟主动臂演练")
    p.add_argument("--leader-port", default="")
    p.add_argument("--top-port", default="")
    p.add_argument("--top-ctrl-port", default="")
    p.add_argument("--wrist-port", default="")
    p.add_argument("--wrist-ip", default="")
    p.add_argument("--max-speed", type=float, default=58.0)
    p.add_argument("--max-acc", type=float, default=240.0)
    p.add_argument("--min-height-mm", type=float, default=15.0)
    p.add_argument("--gripper-gain", type=float, default=None,
                   help="夹爪行程放大倍率（默认读取 star_arm_102ld.json = 4.5，约 20° 满开；越大越灵敏）")
    p.add_argument("--gripper-offset-deg", type=float, default=None,
                   help="夹爪闭合死区偏移（°，默认读取 star_arm_102ld.json = 2.0）")
    p.add_argument("--duration-s", type=float, default=1800.0,
                   help="单次跟随最长时长（秒，默认 1800s = 30 分钟，安全上限）")
    return p.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> int:
    rec = ImitationRecorder(parse_args(argv))
    try:
        rec.start_all()
    except BaseException:
        rec.shutdown(start_failed=True)
        raise
    rec.serve()
    return 0


if __name__ == "__main__":
    sys.exit(main())
