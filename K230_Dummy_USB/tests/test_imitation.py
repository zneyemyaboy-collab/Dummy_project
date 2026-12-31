"""模仿学习工具链离线单元测试（无需真实硬件连接）。"""

from __future__ import annotations

import io
import zipfile
from types import SimpleNamespace

import numpy as np
import torch
from PIL import Image

from tools.imitation.act_model import (
    ACTConfig,
    ACTPolicy,
    TemporalEnsembler,
    load_checkpoint,
    save_checkpoint,
)
from tools.imitation.config import detect_hardware_ports
from tools.imitation.dataset_io import (
    RecordedStep,
    compute_dataset_stats,
    list_episodes,
    load_episode_arrays,
    pack_dataset_zip,
    save_episode,
)
from tools.imitation.train_act import EpisodeChunkDataset


def _dummy_jpeg(color=(40, 120, 220), size=(64, 48)) -> bytes:
    buf = io.BytesIO()
    Image.new("RGB", size, color).save(buf, format="JPEG", quality=80)
    return buf.getvalue()


def test_detect_hardware_ports_by_serial():
    fake = [
        SimpleNamespace(device="COM9", vid=0x1A86, pid=0x55D2,
                        description="USB-Enhanced-SERIAL-A CH342 (COM9)",
                        hwid="USB VID:PID=1A86:55D2 SER=5C38089142 LOCATION=1-2.2:x.0"),
        SimpleNamespace(device="COM11", vid=0x1A86, pid=0x55D2,
                        description="USB-Enhanced-SERIAL-B CH342 (COM11)",
                        hwid="USB VID:PID=1A86:55D2 SER=5C38089142 LOCATION=1-2.2:x.2"),
        SimpleNamespace(device="COM10", vid=0x1A86, pid=0x55D2,
                        description="USB-Enhanced-SERIAL-A CH342 (COM10)",
                        hwid="USB VID:PID=1A86:55D2 SER=5C78108979"),
        SimpleNamespace(device="COM15", vid=0x1209, pid=0xABD1,
                        description="USB 串行设备 (COM15)",
                        hwid="USB VID:PID=1209:ABD1 SER=001000000"),
        SimpleNamespace(device="COM16", vid=0x1A86, pid=0x7523,
                        description="USB-SERIAL CH340 (COM16)",
                        hwid="USB VID:PID=1A86:7523"),
    ]
    ports = detect_hardware_ports(fake)
    assert ports.cam_wrist_ctrl == "COM9"
    assert ports.cam_wrist_repl == "COM11"
    assert ports.cam_top_ctrl == "COM10"
    assert ports.cam_top_otg == "COM15"
    assert ports.leader_arm == "COM16"


def test_dataset_roundtrip_and_zip(tmp_path):
    ds_dir = tmp_path / "pick_blue"
    jpg_top = _dummy_jpeg((20, 100, 220))
    jpg_wrist = _dummy_jpeg((220, 80, 30))

    steps = []
    for t in range(12):
        obs = np.array([t * 1.0, -30.0, 120.0, 0.0, 60.0, 0.0, 1.0 if t < 6 else 0.0], dtype=np.float32)
        act = obs + np.array([0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32)
        steps.append(RecordedStep(
            timestamp=1000.0 + t / 15.0,
            obs_state=obs,
            action=act,
            images={"cam_top": jpg_top, "cam_wrist": jpg_wrist},
            ages_ms={"cam_top": 12.0, "cam_wrist": 18.0},
        ))

    ep0 = save_episode(ds_dir, "pick_blue", steps, fps=15)
    assert ep0.name == "episode_0000"
    assert len(list_episodes(ds_dir)) == 1

    arr = load_episode_arrays(ep0)
    assert arr["obs_state"].shape == (12, 7)
    assert arr["action"].shape == (12, 7)

    stats = compute_dataset_stats(ds_dir)
    assert len(stats["state_mean"]) == 7
    assert all(v >= 1e-2 for v in stats["state_std"])

    zpath = pack_dataset_zip(ds_dir)
    assert zpath.is_file()
    with zipfile.ZipFile(zpath) as zf:
        names = set(zf.namelist())
        assert "pick_blue/meta.json" in names
        assert "pick_blue/episode_0000/data.npz" in names
        assert "pick_blue/episode_0000/cam_top/000000.jpg" in names
        assert "pick_blue/episode_0000/cam_wrist/000011.jpg" in names


def test_act_forward_loss_and_checkpoint_roundtrip(tmp_path):
    cfg = ACTConfig(
        state_dim=7, action_dim=7, chunk_size=10,
        d_model=64, nhead=4, num_encoder_layers=2, num_decoder_layers=2,
        dim_feedforward=128, latent_dim=16,
        camera_names=("cam_top", "cam_wrist"),
        img_size=(64, 64), pretrained_backbone=False,
    )
    model = ACTPolicy(cfg)
    bsz = 2
    imgs = {
        "cam_top": torch.randn(bsz, 3, 64, 64),
        "cam_wrist": torch.randn(bsz, 3, 64, 64),
    }
    state = torch.randn(bsz, 7)
    actions = torch.randn(bsz, 10, 7)
    is_pad = torch.zeros(bsz, 10, dtype=torch.bool)
    is_pad[:, -2:] = True

    out = model(imgs, state, actions=actions, is_pad=is_pad)
    assert out["pred_actions"].shape == (bsz, 10, 7)
    assert torch.isfinite(out["loss"])
    out["loss"].backward()

    # Eval mode (z = 0) + checkpoint save/load
    model.eval()
    stats = {
        "state_mean": [0.0] * 7, "state_std": [1.0] * 7,
        "action_mean": [0.0] * 7, "action_std": [1.0] * 7,
    }
    ckpt = tmp_path / "best.pt"
    save_checkpoint(ckpt, model, stats, extra={"epoch": 5})
    loaded, loaded_stats, extra = load_checkpoint(ckpt, device="cpu")
    assert extra["epoch"] == 5
    assert loaded_stats == stats
    with torch.no_grad():
        p1 = model(imgs, state)["pred_actions"]
        p2 = loaded(imgs, state)["pred_actions"]
    assert torch.allclose(p1, p2, atol=1e-5)


def test_episode_chunk_dataset_and_temporal_ensembler(tmp_path):
    ds_dir = tmp_path / "demo"
    jpg = _dummy_jpeg()
    steps = [
        RecordedStep(
            timestamp=float(t) / 15.0,
            obs_state=np.full(7, float(t), dtype=np.float32),
            action=np.full(7, float(t + 1), dtype=np.float32),
            images={"cam_top": jpg, "cam_wrist": jpg},
            ages_ms={"cam_top": 10.0, "cam_wrist": 10.0},
        )
        for t in range(8)
    ]
    ep = save_episode(ds_dir, "demo", steps, fps=15)
    stats = compute_dataset_stats(ds_dir)
    ds = EpisodeChunkDataset([ep], ("cam_top", "cam_wrist"), stats, chunk_size=10, img_size=(64, 64), augment=False)
    sample = ds[5]  # 剩余 3 步有效，7 步 pad
    assert sample["actions"].shape == (10, 7)
    assert sample["is_pad"].sum().item() == 7
    assert sample["images"]["cam_top"].shape == (3, 64, 64)

    ens = TemporalEnsembler(chunk_size=4, action_dim=2, k=0.01)
    c0 = np.array([[1.0, 2.0], [3.0, 4.0], [5.0, 6.0], [7.0, 8.0]], dtype=np.float32)
    c1 = np.array([[3.0, 4.0], [5.0, 6.0], [7.0, 8.0], [9.0, 10.0]], dtype=np.float32)
    a0 = ens.update(c0)
    a1 = ens.update(c1)
    assert np.allclose(a0, [1.0, 2.0])
    assert np.allclose(a1, [3.0, 4.0])


def test_cam_top_stale_watchdog_auto_reconnects_and_keeps_monotonic_seq(monkeypatch):
    import base64
    import time
    from tools.imitation import cameras as cam_mod

    jpg1 = _dummy_jpeg((20, 100, 220))
    jpg2 = _dummy_jpeg((220, 50, 40))

    def _make_frame_bytes(jpg: bytes, ts: int) -> bytes:
        b64 = base64.b64encode(jpg)
        return b"@@FRM:" + str(len(b64)).encode() + b"," + str(ts).encode() + b"\n" + b64 + b"\n@@END\n"

    class FakeSerial:
        def __init__(self, payload: bytes):
            self._payload = payload
            self._buf = bytearray()
            self._pending_payload = False
            self.closed = False

        @property
        def in_waiting(self) -> int:
            return len(self._buf)

        def write(self, data: bytes) -> int:
            if data == b"\x01":
                self._buf.extend(b"raw REPL; CTRL-B to exit\r\n>")
            elif data == b"\x04":
                self._buf.extend(b"@@TOP_READY\n")
                self._pending_payload = True
            return len(data)

        def flush(self) -> None:
            pass

        def read(self, n: int = 1) -> bytes:
            if not self._buf:
                if self._pending_payload:
                    self._pending_payload = False
                    self._buf.extend(self._payload)
                else:
                    time.sleep(0.01)
                    return b""
            out = bytes(self._buf[:n])
            del self._buf[:n]
            return out

        def close(self) -> None:
            self.closed = True

    sessions = [
        FakeSerial(_make_frame_bytes(jpg1, 100)),                  # 第 1 次发 1 帧后假死断流
        FakeSerial(_make_frame_bytes(jpg2, 200) * 4),              # 重连后恢复发新帧
    ]
    opened = [0]
    resets = [0]

    def fake_open_repl(self):
        idx = min(opened[0], len(sessions) - 1)
        opened[0] += 1
        return sessions[idx]

    def fake_reset(ctrl_port, log):
        resets[0] += 1

    monkeypatch.setattr(cam_mod.CamTopClient, "_open_repl", fake_open_repl)
    monkeypatch.setattr(cam_mod, "_reset_cam_top_via_ctrl", fake_reset)

    client = cam_mod.CamTopClient("FAKE_OTG", "FAKE_CTRL", stale_timeout_s=0.25, log=lambda _: None)
    client.start(wait_ready_s=3.0)
    try:
        f1 = client.latest()
        assert f1 is not None and f1.jpeg == jpg1 and f1.seq == 1
        deadline = time.monotonic() + 3.0
        f2 = f1
        while time.monotonic() < deadline:
            f2 = client.latest()
            if f2 is not None and f2.jpeg == jpg2:
                break
            time.sleep(0.03)
        assert f2 is not None and f2.jpeg == jpg2
        assert f2.seq > f1.seq, "重连后帧序号必须单调递增，避免 MJPEG 推送卡住"
        assert client.reconnects >= 1
        assert resets[0] >= 1
    finally:
        client.stop()


def test_recorder_blocks_stale_camera_frames_and_html_alerts(tmp_path):
    import threading
    import time
    from tools.imitation import cameras as cam_mod, record as rec_mod

    jpg = _dummy_jpeg((10, 200, 10))
    now_m = time.monotonic()
    holder = {"top": cam_mod.CameraFrame("cam_top", jpg, time.time(), now_m - 3.0, 1, 10)}

    rec = object.__new__(rec_mod.ImitationRecorder)
    rec.cameras = ("cam_top",)
    rec.dry_run = True
    rec._tele_mode = "DRY"
    rec._tele_status = "安全演练"
    rec._lock = threading.Lock()
    rec._recording = False
    rec._steps = []
    rec._stale_skips = 0
    rec._last_stale_warn_m = 0.0
    rec._rec_start_m = 0.0
    rec.hub = SimpleNamespace(snapshot_pair=lambda: (holder["top"], None))

    # 1. 陈旧帧（3s 前）禁止启动录制，录制步也被拦截
    ok, msg = rec.cmd_start_episode()
    assert not ok and "冻结" in msg
    step_stale = rec._capture_step_if_fresh(np.zeros(7, np.float32), np.zeros(7, np.float32), now_m=now_m)
    assert step_stale is None and rec._stale_skips == 1

    # 2. 恢复新鲜帧（20ms 前）后正常允许录制并采集
    holder["top"] = cam_mod.CameraFrame("cam_top", jpg, time.time(), now_m - 0.02, 2, 20)
    ok2, _ = rec.cmd_start_episode()
    assert ok2
    step_ok = rec._capture_step_if_fresh(np.zeros(7, np.float32), np.zeros(7, np.float32), now_m=now_m)
    assert step_ok is not None and step_ok.ages_ms["cam_top"] < 100.0

    # 3. 确认板端周期 GC 与网页断连/冻结提醒已就位
    assert "gc.collect()" in cam_mod.CAM_TOP_BOARD_SCRIPT
    assert "alertBar" in rec_mod.DASHBOARD_HTML and "reloadStream" in rec_mod.DASHBOARD_HTML


def test_eval_policy_gripper_shaping_and_defaults():
    from tools.imitation import eval_policy as ep_mod

    # 1. 默认 open_gain=1.0 时 100% 原样直通，完整保留抓取下降期闭合时序
    for g in (0.0, 0.08, 0.25, 0.55, 0.78, 1.0):
        assert abs(ep_mod.shape_hw_gripper(g) - g) < 1e-6

    # 2. 显式开启 open_gain=1.6 时，未进入搬运放盘阶段（boost_active=False）仍原样直通
    assert abs(ep_mod.shape_hw_gripper(0.65, open_gain=1.6, boost_active=False) - 0.65) < 1e-6

    # 3. 阶段门控 ReleaseBoostGate：抓取期张开与初次闭合不放行；连续闭紧搬运后才对托盘放爪放行
    gate = ep_mod.ReleaseBoostGate(carry_steps=4)
    for g in (0.0, 0.50, 0.75, 0.60, 0.30, 0.15):
        assert not gate.update(g)
    for g in (0.05, 0.02, 0.00):
        assert not gate.update(g)
    # 第 4 步连续闭紧 -> 进入搬运态，之后放爪脉冲才放行放大
    assert not gate.update(0.00)  # 完成第 4 步闭紧，从下一步起处于 carrying
    assert gate.carrying
    assert gate.update(0.03)
    assert ep_mod.shape_hw_gripper(0.03, open_gain=1.6, boost_active=True) == 0.0
    assert gate.update(0.25)
    assert abs(ep_mod.shape_hw_gripper(0.25, open_gain=1.6, boost_active=True) - 0.40) < 1e-6
    assert abs(ep_mod.shape_hw_gripper(0.35, open_gain=1.6, boost_active=True) - 0.56) < 1e-6
    # 放爪持续 >=4 步后再闭合回零 -> 自动复位
    for g in (0.35, 0.35, 0.35):
        assert gate.update(g)
    assert not gate.update(0.00)
    assert not gate.carrying

    # 4. 验证默认参数回到实测最稳的 04:16-04:26 原版基线
    args = ep_mod.parse_args(["--checkpoint", "best.pt"])
    assert args.ensemble_k == 0.01
    assert args.grip_hw_gain == 1.0
    assert not args.fold_start
    assert args.min_height_mm == 15.0
    assert args.max_speed == 25.0
    assert args.max_acc == 100.0


def test_act_v2_dual_camera_layer3_2dpe_tray_aug_and_e2e_train(tmp_path):
    from tools.imitation import cameras as cam_mod, dataset_io as dio, train_act as tr_mod

    # 1. 验证 cam_wrist 保持昨晚 20.8 分钟 58.3Hz 零故障的非阻塞 TCP + 零分配模式，且 _worker 绝不调 gc.collect()
    from tools.imitation import config as cfg_mod
    assert cfg_mod.DEFAULT_WRIST_IMG_WIDTH == 640 and cfg_mod.DEFAULT_WRIST_IMG_HEIGHT == 480
    assert cfg_mod.DEFAULT_WRIST_SKIP == 3
    worker_body = cam_mod.CAM_WRIST_START_SCRIPT.split("def _worker():", 1)[1]
    assert "SOCK_STREAM" in cam_mod.CAM_WRIST_START_SCRIPT and "SOCK_DGRAM" not in cam_mod.CAM_WRIST_START_SCRIPT
    assert "bytearray(131072)" in worker_body and "conn.setblocking(False)" in worker_body
    assert "conn.send(mv[sent:chunk_end])" in worker_body and "conn.sendall" not in worker_body
    assert "time.sleep_ms(4)" in worker_body and "gc.collect()" not in worker_body

    # 1b. 验证 CamWristWifiClient 本地 TCP 端到端正常收帧
    import socket as _sock, struct as _struct, threading as _thr
    srv_tcp = _sock.socket(_sock.AF_INET, _sock.SOCK_STREAM)
    srv_tcp.bind(("127.0.0.1", 0))
    srv_tcp.listen(1)
    tcp_port = srv_tcp.getsockname()[1]
    srv_tcp.settimeout(2.0)
    big_jpg = _dummy_jpeg((200, 40, 40), size=(320, 240))

    def _fake_k230_tcp():
        try:
            conn, _ = srv_tcp.accept()
            with conn:
                hdr = b"JPEG" + _struct.pack(">II", len(big_jpg), 12345)
                conn.sendall(hdr + big_jpg)
                time.sleep(0.2)
        finally:
            srv_tcp.close()

    import time
    t_srv = _thr.Thread(target=_fake_k230_tcp, daemon=True)
    t_srv.start()
    wc = cam_mod.CamWristWifiClient("127.0.0.1", tcp_port, log=lambda _: None)
    wc.start(wait_ready_s=3.0)
    try:
        wf = wc.latest()
        assert wf is not None and wf.jpeg == big_jpg and wf.board_ms == 12345 and wf.seq == 1
    finally:
        wc.stop()
        t_srv.join(timeout=1.0)

    # 2. 验证 build_target_actions obs_next 模式：6 轴取前瞻实测轨迹，第 7 维保留夹爪原始命令
    obs = np.array([[float(t), 0, 0, 0, 0, 0, 0.0] for t in range(6)], dtype=np.float32)
    act = np.array([[100.0, 0, 0, 0, 0, 0, 0.7 if t >= 3 else 0.1] for t in range(6)], dtype=np.float32)
    tgt = dio.build_target_actions(obs, act, mode="obs_next", lead_steps=2)
    assert np.allclose(tgt[:, 0], [2.0, 3.0, 4.0, 5.0, 5.0, 5.0])
    assert np.allclose(tgt[:, 6], act[:, 6])

    # 3. 验证 TrayRegionAugment 绝不修改桌面抓取工作区（左下/中央像素 100% 保持不变）
    aug = tr_mod.TrayRegionAugment(p=1.0)
    base = torch.full((3, 192, 256), 0.5, dtype=torch.float32)
    out_img = aug(base)
    assert torch.allclose(out_img[:, :, :int(256 * 0.64)], base[:, :, :int(256 * 0.64)])
    assert torch.allclose(out_img[:, int(192 * 0.42):, :], base[:, int(192 * 0.42):, :])
    assert not torch.allclose(out_img[:, :int(192 * 0.42), int(256 * 0.64):], base[:, :int(192 * 0.42), int(256 * 0.64):])

    # 4. 验证 V1 旧格式 config（不含 backbone_stage / pos_embed_2d）向后兼容
    v1_cfg = ACTConfig.from_dict({
        "state_dim": 7, "action_dim": 7, "chunk_size": 30, "d_model": 64,
        "camera_names": ["cam_top"], "img_size": [224, 224], "pretrained_backbone": False,
    })
    assert v1_cfg.backbone_stage == "layer4" and not v1_cfg.pos_embed_2d

    # 5. 端到端 V2 双视角小规模训练 + 内存缓存 + checkpoint 往返推理
    ds_dir = tmp_path / "pick_v2_dual"
    jpg_top = _dummy_jpeg((30, 110, 210), size=(80, 60))
    jpg_wrist = _dummy_jpeg((210, 90, 40), size=(80, 60))
    for ep_idx in range(2):
        steps = [
            RecordedStep(
                timestamp=1000.0 + t / 15.0,
                obs_state=np.array([ep_idx + t * 0.5, -30.0 + t, 140.0 - t, 0.0, 10.0, 0.0, 0.0 if t < 5 else 0.8], dtype=np.float32),
                action=np.array([ep_idx + t * 0.5 + 1.0, -28.0 + t, 138.0 - t, 0.0, 10.0, 0.0, 0.0 if t < 5 else 0.8], dtype=np.float32),
                images={"cam_top": jpg_top, "cam_wrist": jpg_wrist},
                ages_ms={"cam_top": 10.0, "cam_wrist": 14.0},
            )
            for t in range(10)
        ]
        save_episode(ds_dir, "pick_v2_dual", steps, fps=15, cameras=("cam_top", "cam_wrist"))

    zpath = pack_dataset_zip(ds_dir)
    with zipfile.ZipFile(zpath) as zf:
        znames = set(zf.namelist())
        assert {"act_model.py", "dataset_io.py", "train_act.py"}.issubset(znames)

    out_dir = tmp_path / "run_v2"
    args = tr_mod.parse_args([
        "--data_dir", str(ds_dir),
        "--out_dir", str(out_dir),
        "--epochs", "2",
        "--batch_size", "4",
        "--chunk_size", "8",
        "--d_model", "64",
        "--img_size", "64,96",
        "--num_workers", "0",
        "--cpu",
        "--no_pretrained",
    ])
    best_pt = tr_mod.train(args)
    assert best_pt.is_file()
    loaded, _, extra = load_checkpoint(best_pt, device="cpu")
    assert loaded.cfg.backbone_stage == "layer3"
    assert loaded.cfg.pos_embed_2d is True
    assert loaded.cfg.img_size == (64, 96)
    assert loaded.cfg.camera_names == ("cam_top", "cam_wrist")
    assert extra["target_mode"] == "obs_next"
    with torch.no_grad():
        pred = loaded(
            {"cam_top": torch.randn(1, 3, 64, 96), "cam_wrist": torch.randn(1, 3, 64, 96)},
            torch.randn(1, 7),
        )["pred_actions"]
    assert pred.shape == (1, 8, 7) and torch.isfinite(pred).all()


def test_startup_optimizations_parallel_hub_warm_probe_and_gripper_slew(monkeypatch):
    import ast
    import time
    from tools.imitation import cameras as cam_mod, record as rec_mod

    # 1. 板端脚本均保持纯 ASCII 与合法 Python 语法（防 UART 丢字节/编码错误）
    top_src = (
        cam_mod.CAM_TOP_BOARD_SCRIPT
        .replace("__W__", "640").replace("__H__", "480").replace("__SKIP__", "2")
    )
    wrist_src = (
        cam_mod.CAM_WRIST_START_SCRIPT
        .replace("__PORT__", "8088").replace("__W__", "640").replace("__H__", "480")
        .replace("__SKIP__", "3").replace("__SSID__", "'test'").replace("__PWD__", "'12345678'")
    )
    assert top_src.isascii() and wrist_src.isascii()
    ast.parse(top_src)
    ast.parse(wrist_src)

    # 2. DualCameraHub.start() 在双相机都启用时必须并行启动（总耗时 < 两者串行之和）
    hub = cam_mod.DualCameraHub(
        top_data_port="COM15", top_ctrl_port="COM10",
        wrist_repl_port="COM11", wrist_ip="192.168.3.14",
        enable_top=True, enable_wrist=True, log=lambda _: None,
    )

    def _fake_wrist(info):
        time.sleep(0.15)
        info["cam_wrist"] = "192.168.3.14:8088"

    def _fake_top(info):
        time.sleep(0.15)
        info["cam_top"] = "COM15"

    monkeypatch.setattr(hub, "_start_wrist", _fake_wrist)
    monkeypatch.setattr(hub, "_start_top", _fake_top)
    t0 = time.monotonic()
    info = hub.start()
    dt = time.monotonic() - t0
    assert info == {"cam_wrist": "192.168.3.14:8088", "cam_top": "COM15"}
    assert dt < 0.27, f"双相机应当并行启动而非串行（实际耗时 {dt:.3f}s）"
