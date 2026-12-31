#!/usr/bin/env python3
"""ACT 策略真机闭环推理部署脚本（带 Temporal Ensembling + tele_stream 板端安全裁决）。

安全空跑（加载权重 + 实时双相机推理 + 打印预测关节角，不动真实机械臂）：
    python tools/imitation/eval_policy.py --checkpoint runs/pick_blue_cube/best.pt

真机自主闭环执行（全程经 tele_stream 板端离桌下限、限速、碰撞包络与 300 ms 看门狗保护）：
    python tools/imitation/eval_policy.py --checkpoint runs/pick_blue_cube/best.pt --execute I_UNDERSTAND_MOTION
"""

from __future__ import annotations

import argparse
import io
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import serial
import torch
from PIL import Image
from torchvision import transforms

_ROOT = Path(__file__).resolve().parents[2]
for _p in (_ROOT, _ROOT / "tools"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from tools.imitation.act_model import TemporalEnsembler, load_checkpoint
from tools.imitation.cameras import DualCameraHub
from tools.imitation.config import (
    DEFAULT_FPS, DEFAULT_WRIST_SKIP, DUAL_WRIST_SKIP, detect_hardware_ports, ensure_workbench_sdk_on_path,
)
from tools.imitation.train_act import IMAGENET_MEAN, IMAGENET_STD


# 与 41 条训练数据一致的起始观察位（完全收起不遮挡 cam_top 视野，且安全落在 ±2.5° 软限位内）
TRAIN_START_DEG = (-2.0, -72.0, 177.0, -2.0, -13.5, 0.0)


def shape_hw_gripper(
    raw_grip: float,
    *,
    close_deadband: float = 0.10,
    open_threshold: float = 0.18,
    open_gain: float = 1.0,
    boost_active: bool = True,
) -> float:
    """仅作用于物理舵机 PWM 的夹爪映射（严禁回喂给模型 obs_state[6]，避免正反馈锁死）：
    - 当 open_gain <= 1.0（默认）或未处于搬运放盘阶段（boost_active=False）时，100% 原样直通模型输出，
      保证抓取下降期的夹爪闭合时序与训练数据完全一致；
    - 仅当显式开启 open_gain > 1.0 且已进入搬运态（boost_active=True）时，搬运残留低值（<=0.10）
      钳零满力夹紧，托盘放爪脉冲（>=0.18）按 open_gain 放大物理开度确保方块干脆落盘。"""
    g = float(np.clip(raw_grip, 0.0, 1.0))
    if open_gain <= 1.0 or not boost_active:
        return g
    if g <= close_deadband:
        return 0.0
    if g < open_threshold:
        ratio = (g - close_deadband) / max(1e-6, open_threshold - close_deadband)
        return float(min(1.0, open_threshold * open_gain * ratio))
    return float(min(1.0, g * open_gain))


class ReleaseBoostGate:
    """只对“抓取闭紧搬运之后的托盘放爪”放行物理增益，绝不干扰首次抓取的张开与闭合时序。"""

    def __init__(self, *, open_seen_thresh: float = 0.40, close_thresh: float = 0.10, carry_steps: int = 8):
        self.open_seen_thresh = float(open_seen_thresh)
        self.close_thresh = float(close_thresh)
        self.carry_steps = int(carry_steps)
        self.seen_open = False
        self.closed_streak = 0
        self.carrying = False
        self.released_steps = 0

    def reset(self) -> None:
        self.seen_open = False
        self.closed_streak = 0
        self.carrying = False
        self.released_steps = 0

    def update(self, raw_grip: float) -> bool:
        g = float(np.clip(raw_grip, 0.0, 1.0))
        if not self.carrying:
            if g >= self.open_seen_thresh:
                self.seen_open = True
                self.closed_streak = 0
            elif self.seen_open and g <= self.close_thresh:
                self.closed_streak += 1
                if self.closed_streak >= self.carry_steps:
                    self.carrying = True
                    self.released_steps = 0
            else:
                self.closed_streak = 0
            return False

        # 已处于搬运态：对放爪张开持续放行；放完回闭后自动复位等待下一轮抓取
        if g > self.close_thresh:
            self.released_steps += 1
        elif self.released_steps >= 4:
            self.reset()
            return False
        return True


def make_eval_transform(img_size: tuple[int, int]) -> transforms.Compose:
    return transforms.Compose([
        transforms.Resize(img_size, interpolation=transforms.InterpolationMode.BICUBIC),
        transforms.ToTensor(),
        transforms.Normalize(mean=IMAGENET_MEAN, std=IMAGENET_STD),
    ])


def run_eval(args: argparse.Namespace) -> int:
    ensure_workbench_sdk_on_path()
    from workbench import leader as ld
    from tools.servo import tele_stream as tl

    ckpt_path = Path(args.checkpoint)
    if not ckpt_path.is_file():
        raise FileNotFoundError(f"未找到模型权重：{ckpt_path}")

    device = torch.device("cuda" if torch.cuda.is_available() and not args.cpu else "cpu")
    model, norm_stats, extra = load_checkpoint(ckpt_path, device=device)
    cfg = model.cfg
    tf = make_eval_transform(cfg.img_size)
    ensembler = TemporalEnsembler(cfg.chunk_size, cfg.action_dim, k=float(args.ensemble_k))

    s_mean = np.asarray(norm_stats["state_mean"], dtype=np.float32)
    s_std = np.asarray(norm_stats["state_std"], dtype=np.float32)
    a_mean = np.asarray(norm_stats["action_mean"], dtype=np.float32)
    a_std = np.asarray(norm_stats["action_std"], dtype=np.float32)

    dry_run = (args.execute != "I_UNDERSTAND_MOTION")
    ports = detect_hardware_ports()
    print(
        f"=== ACT 策略部署启动 ===\n"
        f"权重: {ckpt_path.name} (epoch={extra.get('epoch')}, val_l1={extra.get('val_l1')})\n"
        f"设备: {device} | 相机: {cfg.camera_names} | 模式: {'安全空跑 (不动臂)' if dry_run else '真机闭环执行'}\n"
        f"安全限制: 速度 ≤ {args.max_speed}°/s | 离桌 ≥ {args.min_height_mm} mm | 最长 {args.duration_s} s\n"
        f"按 Ctrl-C 随时安全停止。"
    )

    hub = DualCameraHub(
        top_data_port=args.top_port or ports.cam_top_otg,
        top_ctrl_port=args.top_ctrl_port or ports.cam_top_ctrl,
        wrist_repl_port=args.wrist_port or ports.cam_wrist_repl,
        wrist_ip=args.wrist_ip or None,
        enable_top=("cam_top" in cfg.camera_names),
        enable_wrist=("cam_wrist" in cfg.camera_names),
        wrist_skip=getattr(args, "wrist_skip", None) or (DUAL_WRIST_SKIP if dry_run else DEFAULT_WRIST_SKIP),
    )

    lock = threading.Lock()
    obs_state = np.array(list(ld.FOLLOW_START_DEG) + [0.0], dtype=np.float32)
    last_grip = [0.0]
    tele_mode = ["DRY" if dry_run else "INIT"]
    channel = None
    tele_port = None
    tele_thread = None

    try:
        hub.start()

        if not dry_run:
            wrist_port = args.wrist_port or ports.cam_wrist_repl
            if not wrist_port:
                raise RuntimeError("未检测到 cam_wrist / Dummy 串口 (COM11)")
            settings = tl.TeleSettings(
                max_speed_deg_s=float(args.max_speed),
                max_acc_deg_s2=float(args.max_acc),
                sync_speed_deg_s=18.0,
                min_height_mm=float(args.min_height_mm),
                duration_s=float(args.duration_s),
                gripper=True,
            )
            channel = tl.TeleChannel()
            tele_port = serial.Serial(port=None, baudrate=115200, timeout=0.2, write_timeout=2.0)
            tele_port.dtr = False
            tele_port.rts = False
            tele_port.port = wrist_port
            tele_port.open()

            def _on_ev(ev: dict) -> None:
                tele_mode[0] = str(ev.get("s", "?"))
                q10 = ev.get("q")
                if q10 and len(q10) == 6:
                    with lock:
                        obs_state[:6] = np.array([v / 10.0 for v in q10], dtype=np.float32)
                        obs_state[6] = last_grip[0]

            def _worker() -> None:
                try:
                    tl.run_session(tele_port, settings, channel, emit=print, on_event=_on_ev)
                except Exception as exc:
                    print(f"[TELE] 异常：{exc}")
                finally:
                    tele_mode[0] = "E"

            tele_thread = threading.Thread(target=_worker, daemon=True)
            tele_thread.start()
            print("等待真机展开到起始观察位并进入跟随通道...")
            t_wait = time.monotonic()
            while not channel.ready and not channel.closed and time.monotonic() - t_wait < 40.0:
                time.sleep(0.1)
            if not channel.ready:
                raise RuntimeError("真机通道未能就绪")

        dt = 1.0 / float(args.fps)
        t_start = time.monotonic()
        step_i = 0
        synced_follow = dry_run
        folded_ready = dry_run or (not bool(args.fold_start))
        fold_start_m = None
        last_stale_warn = 0.0
        target_start = np.asarray(TRAIN_START_DEG, dtype=np.float32)
        release_gate = ReleaseBoostGate()

        with torch.no_grad():
            while time.monotonic() - t_start < float(args.duration_s):
                if channel is not None and channel.closed:
                    print("真机通道已关闭，结束推理。")
                    break

                loop_t0 = time.monotonic()
                with lock:
                    cur_state = obs_state.copy()

                # 真机尚未进入 F（跟随中）前：只发当前实测关节角完成瞬时同步，不推进 TemporalEnsembler
                if not dry_run and tele_mode[0] != "F":
                    if channel is not None and channel.ready and not channel.closed:
                        channel.send([float(v) for v in cur_state[:6]], int(round(last_grip[0] * 1000.0)))
                    time.sleep(0.03)
                    continue
                if not synced_follow:
                    synced_follow = True
                    fold_start_m = time.monotonic()
                    if folded_ready:
                        ensembler.reset()
                        release_gate.reset()
                        t_start = time.monotonic()
                        print(">>> 真机已进入跟随态，ACT 闭环策略开始接管！<<<", flush=True)
                    else:
                        print("正在平滑收回到训练同款观察位（移出相机视野）...", flush=True)

                # 可选（--fold-start）：先平滑收回到折起观察位再交由 ACT 接管
                if not folded_ready:
                    err_fold = float(np.max(np.abs(cur_state[:5] - target_start[:5])))
                    elapsed_fold = time.monotonic() - (fold_start_m or time.monotonic())
                    if err_fold > 3.0 and elapsed_fold < 4.5:
                        if channel is not None and channel.ready and not channel.closed:
                            channel.send([float(v) for v in TRAIN_START_DEG], 0)
                        time.sleep(0.03)
                        continue
                    folded_ready = True
                    time.sleep(0.25)
                    ensembler.reset()
                    release_gate.reset()
                    t_start = time.monotonic()
                    print(">>> 已就位训练同款观察位，ACT 闭环策略开始接管！<<<", flush=True)

                top_f, wrist_f = hub.snapshot_pair()
                img_tensors = {}
                missing = False
                now_m = time.monotonic()
                for cam in cfg.camera_names:
                    f = top_f if cam == "cam_top" else wrist_f
                    if f is None or (now_m - f.mono_time) * 1000.0 > 1500.0:
                        missing = True
                        break
                    with Image.open(io.BytesIO(f.jpeg)) as im:
                        img_tensors[cam] = tf(im.convert("RGB")).unsqueeze(0).to(device)
                if missing:
                    if channel is not None and channel.ready and not channel.closed:
                        channel.send([float(v) for v in cur_state[:6]], int(round(last_grip[0] * 1000.0)))
                    if now_m - last_stale_warn >= 2.0:
                        last_stale_warn = now_m
                        print("[EVAL] 警告：相机画面陈旧，原地保持等待自动恢复...", flush=True)
                    time.sleep(0.03)
                    continue

                st_norm = torch.from_numpy((cur_state - s_mean) / s_std).unsqueeze(0).to(device)

                t_inf0 = time.monotonic()
                pred_norm = model(img_tensors, st_norm, actions=None)["pred_actions"][0].cpu().numpy()
                inf_ms = (time.monotonic() - t_inf0) * 1000.0

                pred_chunk = pred_norm * a_std + a_mean
                act = ensembler.update(pred_chunk)
                joints = [float(v) for v in act[:6]]
                # 关键：obs_state[6] 严格回喂模型原始输出 grip_model；物理增益默认 1.0 原样直通，
                # 即便显式开启 >1.0 也仅在“夹紧搬运后进入放盘阶段”放行，绝不拖慢抓取闭合
                grip_model = float(np.clip(act[6], 0.0, 1.0))
                boost_active = release_gate.update(grip_model)
                grip_hw = shape_hw_gripper(
                    grip_model,
                    open_threshold=float(args.grip_open_threshold),
                    open_gain=float(args.grip_hw_gain),
                    boost_active=boost_active,
                )
                last_grip[0] = grip_model

                if channel is not None and channel.ready and not channel.closed:
                    channel.send(joints, int(round(grip_hw * 1000.0)))
                elif dry_run:
                    with lock:
                        obs_state[:] = np.array(joints + [grip_model], dtype=np.float32)

                step_i += 1
                if step_i % max(1, int(args.fps // 2)) == 1:
                    q_str = ", ".join(f"{v:5.1f}" for v in joints)
                    print(f"[step {step_i:04d} | {tele_mode[0]} | infer={inf_ms:4.1f}ms] 目标=[{q_str}] 爪={grip_model:.2f}(舵机{grip_hw:.2f})", flush=True)

                sleep_s = dt - (time.monotonic() - loop_t0)
                if sleep_s > 0:
                    time.sleep(sleep_s)
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，正在安全停机...")
    finally:
        if channel is not None:
            channel.stop(return_home=not args.no_return_home)
        if tele_thread is not None:
            tele_thread.join(timeout=25.0)
            if tele_thread.is_alive():
                print("[EVAL] 警告：板端回位等待超过 25s，即将关闭串口。")
        if tele_port is not None:
            try:
                tele_port.close()
            except Exception:
                pass
        hub.stop(stop_wrist_board=False)
        print("策略部署已安全退出。")
    return 0


def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ACT 模仿学习策略真机部署桥")
    p.add_argument("--checkpoint", required=True, help="云端训好的 best.pt 路径")
    p.add_argument("--execute", default="", help="传入 I_UNDERSTAND_MOTION 启用真机运动，默认空跑")
    p.add_argument("--fps", type=int, default=DEFAULT_FPS)
    p.add_argument("--ensemble-k", type=float, default=0.01, help="Temporal Ensembling 衰减系数（默认 0.01 最平滑精准）")
    p.add_argument("--grip-open-threshold", type=float, default=0.18, help="物理舵机放爪放大阈值（仅在搬运放盘阶段生效）")
    p.add_argument("--grip-hw-gain", type=float, default=1.0, help="托盘放爪物理开度放大倍率（默认 1.0 原样直通；可设 1.5~1.6 仅助推放盘）")
    p.add_argument("--max-speed", type=float, default=25.0, help="部署期关节限速 °/s（推荐 25~30 °/s）")
    p.add_argument("--max-acc", type=float, default=100.0)
    p.add_argument("--min-height-mm", type=float, default=15.0)
    p.add_argument("--duration-s", type=float, default=30.0)
    p.add_argument("--fold-start", action="store_true", help="启动后先收回折起观察位（默认关闭，直接从观察位开抓）")
    p.add_argument("--no-return-home", action="store_true")
    p.add_argument("--cpu", action="store_true")
    p.add_argument("--top-port", default="")
    p.add_argument("--top-ctrl-port", default="")
    p.add_argument("--wrist-port", default="")
    p.add_argument("--wrist-ip", default="")
    p.add_argument("--wrist-skip",type=int,choices=(1,2,3),default=None,
                   help="仅配置腕部相机每 N 帧发送一帧，空跑默认 1，实机共板保留原值 3")
    return p.parse_args(argv)


if __name__ == "__main__":
    sys.exit(run_eval(parse_args()))
