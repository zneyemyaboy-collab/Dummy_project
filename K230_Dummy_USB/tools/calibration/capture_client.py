#!/usr/bin/env python3
"""通过 COM11 引导采集 K230 相机内参图片。

本工具只会启动 ``calibration_capture``、保存相机帧并下载文件；它不会
导入 Dummy 控制模块，也不会发送机械臂或夹爪指令。采集前读取脱机运行
标志及已加载控制器的授权状态；退出时保持REPL，不软重启K230。
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import re
import sys
import time

import cv2
import numpy as np
import serial


PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from tools.upload_canmv_files import (  # noqa: E402
    BAUDRATE,
    PROMPT,
    command,
    enter_friendly_repl,
    find_k230_port,
    upload,
)


REMOTE_CAPTURE_DIR = "/sdcard/calibration_frames"
DEFAULT_OUTPUT_DIR = PROJECT_ROOT / "calibration_data" / "intrinsics"
CAPTURE_MODULE = PROJECT_ROOT / "canmv" / "calibration_capture.py"
MARKER_LINE = re.compile(r"^({marker})\s+(.+?)\r?$", re.MULTILINE)
SAFE_REMOTE_FILE = re.compile(
    r"^/sdcard/calibration_frames/[A-Za-z0-9_-]+_[0-9]{4}\.(?:jpg|json)$"
)


def _marker_value(response: bytes, marker: str) -> str:
    """提取 REPL 输出中的独立标记行，避开命令回显。"""

    text = response.decode("utf-8", "replace")
    pattern = re.compile(
        MARKER_LINE.pattern.format(marker=re.escape(marker)),
        MARKER_LINE.flags,
    )
    matches = pattern.findall(text)
    if not matches:
        raise RuntimeError(f"K230 未返回 {marker}；原始响应：{text!r}")
    return matches[-1][1].strip()


def _checked_remote_path(path: str) -> str:
    if not SAFE_REMOTE_FILE.fullmatch(path):
        raise ValueError(f"拒绝访问标定目录以外的远端文件：{path!r}")
    return path


def _remote_eval(port: serial.Serial, marker: str, expression: str,
                 timeout: float = 30.0) -> str:
    response = command(
        port,
        f"print({marker!r},{expression})",
        timeout=timeout,
    )
    return _marker_value(response, marker)


def deploy_capture_module(port: serial.Serial) -> None:
    """只部署标定采集模块，不改动主程序和通信协议。"""

    # 上一次电脑端异常退出时，K230 可能仍保留已启动的采集会话。先显式
    # 释放旧 Sensor，避免重新导入模块后出现摄像头资源占用。
    command(
        port,
        "import sys; _old_cal=sys.modules.get('calibration_capture'); "
        "_old_cal.stop() if _old_cal else None; del _old_cal",
        timeout=20.0,
    )
    upload(port, CAPTURE_MODULE, "/sdcard/calibration_capture.py")
    command(
        port,
        "import sys,gc; sys.modules.pop('calibration_capture',None); gc.collect()",
    )


def start_capture(port: serial.Serial, warmup_frames: int) -> None:
    result = _remote_eval(
        port,
        "__CAL_START__",
        "__import__('calibration_capture').start(%d)" % warmup_frames,
        timeout=60.0,
    )
    if result != "True":
        raise RuntimeError(f"K230 标定相机启动失败，返回值={result}")


def stop_capture(port: serial.Serial) -> None:
    try:
        _remote_eval(
            port,
            "__CAL_STOP__",
            "__import__('calibration_capture').stop()",
            timeout=20.0,
        )
    except Exception as error:
        print(f"[警告] 释放标定相机时未收到正常响应：{error}")


def request_capture(port: serial.Serial, label: str, quality: int) -> str:
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,24}", label):
        raise ValueError("采集标签只能包含字母、数字、下划线和连字符")
    value = _remote_eval(
        port,
        "__CAL_PATH__",
        "repr(__import__('calibration_capture').capture(%r,%d))"
        % (label, quality),
        timeout=30.0,
    )
    try:
        path = ast.literal_eval(value)
    except (SyntaxError, ValueError) as error:
        raise RuntimeError(f"无法解析 K230 返回的照片路径：{value!r}") from error
    if not isinstance(path, str):
        raise RuntimeError(f"K230 返回了非字符串照片路径：{path!r}")
    return _checked_remote_path(path)


def download_file(port: serial.Serial, remote_path: str,
                  output_dir: Path, *, chunk_bytes: int = 384) -> Path:
    """分块下载一个文件，并用远端/本地 SHA-256 双向校验。"""

    if not isinstance(chunk_bytes, int) or not 1 <= chunk_bytes <= 4096:
        raise ValueError("下载分块大小必须为 1～4096 字节")
    remote_path = _checked_remote_path(remote_path)
    output_dir.mkdir(parents=True, exist_ok=True)
    destination = output_dir / Path(remote_path).name
    partial = destination.with_name(destination.name + ".part")
    partial.unlink(missing_ok=True)

    size_text = _remote_eval(
        port,
        "__CAL_SIZE__",
        "__import__('os').stat(%r)[6]" % remote_path,
    )
    expected_size = int(size_text)
    command(
        port,
        "import ubinascii,hashlib; "
        f"_cal_dl=open({remote_path!r},'rb'); _cal_hash=hashlib.sha256()",
    )

    received = 0
    try:
        with partial.open("wb") as stream:
            while received < expected_size:
                response = command(
                    port,
                    f"_cal_chunk=_cal_dl.read({chunk_bytes}); "
                    "_cal_hash.update(_cal_chunk); "
                    "print('__CAL_CHUNK__',ubinascii.hexlify(_cal_chunk).decode())",
                    timeout=10.0,
                )
                hex_text = _marker_value(response, "__CAL_CHUNK__")
                chunk = bytes.fromhex(hex_text)
                if not chunk:
                    raise RuntimeError(
                        f"远端文件提前结束：应收 {expected_size}，已收 {received}")
                stream.write(chunk)
                received += len(chunk)

        remote_digest = _remote_eval(
            port,
            "__CAL_DIGEST__",
            "ubinascii.hexlify(_cal_hash.digest()).decode()",
        )
    finally:
        try:
            command(
                port,
                "_cal_dl.close(); "
                "del _cal_dl,_cal_hash,_cal_chunk; "
                "__import__('gc').collect()",
            )
        except Exception:
            pass

    if received != expected_size:
        raise RuntimeError(
            f"下载长度不匹配：远端={expected_size}，本地={received}")
    local_digest = hashlib.sha256(partial.read_bytes()).hexdigest()
    if local_digest != remote_digest:
        raise RuntimeError(
            f"SHA-256 校验失败：远端={remote_digest}，本地={local_digest}")
    os.replace(partial, destination)
    return destination


def download_capture(port: serial.Serial, remote_image: str,
                     output_dir: Path, *, chunk_bytes: int = 384) -> tuple[Path, Path]:
    image_path = download_file(port, remote_image, output_dir, chunk_bytes=chunk_bytes)
    metadata_path = download_file(
        port,
        remote_image.rsplit(".", 1)[0] + ".json",
        output_dir,
    )
    return image_path, metadata_path


def analyze_image(image_path: Path) -> dict[str, object]:
    """给操作者即时反馈；最终是否采用仍由内参求解器决定。"""

    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError(f"OpenCV 无法读取下载的照片：{image_path}")
    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_APRILTAG_36h11)
    detector = cv2.aruco.ArucoDetector(dictionary)
    corners, ids, _ = detector.detectMarkers(image)
    count = 0 if ids is None else int(len(ids))
    blur_score = float(cv2.Laplacian(image, cv2.CV_64F).var())
    coverage = 0.0
    if corners:
        points = np.concatenate([item.reshape(-1, 2) for item in corners])
        span = np.ptp(points, axis=0)
        coverage = float((span[0] * span[1]) / (image.shape[1] * image.shape[0]))
    return {
        "width": int(image.shape[1]),
        "height": int(image.shape[0]),
        "tag_count": count,
        "blur_score": blur_score,
        "coverage": coverage,
        "usable": count >= 8 and blur_score >= 20.0 and coverage >= 0.08,
    }


def check_capture_safety(port: serial.Serial) -> dict:
    """只读检查；脱机启用/运行或运动授权存在时拒绝采集。"""

    response = command(
        port,
        "import os,sys; _cap_dc=sys.modules.get('dummy_controller'); "
        "_cap_names=os.listdir('/sdcard'); "
        "print('__CAL_SAFETY__',{'offline_enabled':"
        "'offline_motion_test.enable' in _cap_names,'offline_running':"
        "'offline_motion_test.running' in _cap_names,'authorization':"
        "_cap_dc.get_controller().authorization_status(log=False) "
        "if _cap_dc is not None else None}); del _cap_dc,_cap_names",
        timeout=15.0,
    )
    state = ast.literal_eval(_marker_value(response, "__CAL_SAFETY__"))
    if (not isinstance(state, dict) or
            not all(key in state for key in
                    ("offline_enabled", "offline_running", "authorization"))):
        raise RuntimeError("无法完整确认采集前安全状态，未启动相机")
    auth = state["authorization"]
    if (state["offline_enabled"] is not False or state["offline_running"] is not False
            or (auth is not None and (not isinstance(auth, dict)
                or auth.get("motion_armed") is not False
                or auth.get("maintenance_armed") is not False))):
        raise RuntimeError(
            "脱机程序已启用/运行或运动授权未锁定，拒绝采集：%r。"
            "请先下线脱机程序并结束运动。" % state)
    return state


def run_session(arguments: argparse.Namespace) -> int:
    output_dir = Path(arguments.output).resolve()
    fixed_board = bool(arguments.fixed_board)
    eye_in_hand = bool(arguments.eye_in_hand)
    if fixed_board and eye_in_hand:
        raise ValueError("--fixed-board 与 --eye-in-hand 不能同时使用")
    if fixed_board and not arguments.allow_fixed_camera_model:
        raise ValueError(
            "本机相机安装在机械臂末端；禁止按固定相机采集。"
            "如确实连接了外部固定相机，必须显式添加 --allow-fixed-camera-model")
    if eye_in_hand:
        if arguments.count != 1:
            raise ValueError(
                "Eye-in-Hand 必须使用 --count 1，确保一张照片只绑定一个静止姿态")
        if arguments.joints is None:
            raise ValueError("Eye-in-Hand 必须用 --joints 提供拍照时的六轴角")
    port_name = find_k230_port(arguments.port)
    print("=" * 62)
    if eye_in_hand:
        print(" K230 Eye-in-Hand 同步单姿态采集工具（不会控制机械臂或夹爪）")
    elif fixed_board:
        print(" K230 Eye-to-Hand 外部固定相机采集工具（不会控制机械臂或夹爪）")
    else:
        print(" K230 相机内参采集工具（不会控制机械臂或夹爪）")
    print(f" 串口：{port_name} @ {arguments.baud}")
    print(f" 保存目录：{output_dir}")
    print("=" * 62)
    print("请关闭 miniterm/CanMV 串口监视器，确保 COM11 未被占用。")
    print("标定纸必须完整贴合硬质平板，不能手持裸纸或让纸面弯曲。")
    if fixed_board:
        print("机械臂、夹爪和指针必须退出画面；相机和标定板从此刻起都不能移动。")
        print("整张标定板应位于画面中央，至少 8 个码完整可见，建议 15～30 个。")
    elif eye_in_hand:
        print("标定板必须固定；末端相机在本次单张曝光期间必须完全静止。")
        print("本次照片将与 joints_deg=%s 绑定。" %
              ([round(value, 6) for value in arguments.joints],))

    captured = 0
    usable_count = 0
    serial_port = serial.Serial(
        port=None, baudrate=arguments.baud, timeout=0.1, write_timeout=2.0)
    # 必须在open之前固定控制线，避免采集开始时产生复位脉冲。
    serial_port.dtr = False
    serial_port.rts = False
    serial_port.port = port_name
    with serial_port as port:
        enter_friendly_repl(port)
        check_capture_safety(port)
        try:
            if not arguments.no_deploy:
                print("[准备] 正在同步 K230 标定采集模块……")
                deploy_capture_module(port)
            print("[准备] 正在启动摄像头并等待曝光稳定……")
            start_capture(port, arguments.warmup_frames)
            if fixed_board:
                print("[就绪] 摄像头已启动。保持相机和标定板完全不动。")
                print("确认机械臂已退出画面，标签无遮挡后再开始采集。")
            else:
                print("[就绪] 摄像头已启动。固定相机不要再移动，只移动硬质标定板。")
                print("握住平板背面或无图案边缘，手指不要压弯纸面或遮挡标签。")
            if arguments.count is None:
                print("每换一个角度后按回车拍照；输入 q 回车完成采集。")
            else:
                print(f"非交互测试模式：将自动采集 {arguments.count} 张。")

            while True:
                if arguments.count is None:
                    choice = input(
                        f"\n第 {captured + 1} 张：摆好标定板后按回车 [q=结束] > "
                    ).strip()
                    if choice.lower() in {"q", "quit", "exit"}:
                        break
                elif captured >= arguments.count:
                    break
                print("[采集] 正在拍照、下载并校验，请保持标定板静止……")
                remote_image = request_capture(
                    port, arguments.label, arguments.quality)
                image_path, metadata_path = download_capture(
                    port, remote_image, output_dir)
                if eye_in_hand:
                    metadata = json.loads(
                        metadata_path.read_text(encoding="utf-8"))
                    metadata.update({
                        "camera_mount": "eye_in_hand",
                        "camera_mount_frame": "wrist_before_j6",
                        "board_fixed_in_base": True,
                        "joints_deg": list(map(float, arguments.joints)),
                        "synchronization": (
                            "joints supplied for this single stationary frame"),
                    })
                    metadata_path.write_text(
                        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
                        encoding="utf-8",
                    )
                result = analyze_image(image_path)
                captured += 1
                if result["usable"]:
                    usable_count += 1
                state = "合格" if result["usable"] else "建议重拍"
                print(
                    "[%s] %s | AprilTag=%d/30 | 清晰度=%.1f | 画面覆盖=%.0f%%"
                    % (
                        state,
                        image_path.name,
                        result["tag_count"],
                        result["blur_score"],
                        result["coverage"] * 100.0,
                    )
                )
                if not result["usable"]:
                    print("提示：让标定板更清晰、面积更大，并保证至少 8 个码完整可见。")
        except KeyboardInterrupt:
            print("\n[提示] 收到 Ctrl+C，正在安全结束采集……")
        finally:
            stop_capture(port)
            print("[结束] 相机采集已停止，K230保持REPL；未执行软重启。")

    print(f"\n采集结束：本次下载 {captured} 张照片，合格 {usable_count} 张。")
    if eye_in_hand:
        if usable_count != 1:
            print("[未通过] Eye-in-Hand 单姿态照片不合格，不能写入样本集。")
            return 2
        print("[通过] 照片与六轴角已绑定；换姿态前先退出并恢复正常控制程序。")
        return 0
    if fixed_board:
        if usable_count != captured or usable_count < 3:
            print("[未通过] 固定标定板照片存在不合格样本，不能继续位姿求解。")
            print("请按提示调整视野后重新采集；不要把本批照片用于标定。")
            return 2
        print("[通过] 固定标定板照片均合格，可以继续求解 T_camera_board。")
        return 0
    if captured < 15:
        print("建议最终采集 15～25 张不同位置、距离和倾角的合格照片。")
    else:
        print("样本数量已达到内参求解建议值，可以运行内参标定。")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="从 K230 采集、下载并检查相机内参照片（无机械臂动作）")
    parser.add_argument("--port", default="COM11", help="K230 用户串口，默认 COM11")
    parser.add_argument("--baud", type=int, default=BAUDRATE)
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT_DIR))
    parser.add_argument("--quality", type=int, default=95, choices=range(70, 101))
    parser.add_argument(
        "--label",
        default="intrinsics",
        help="远端照片文件名前缀，只允许字母、数字、下划线和连字符",
    )
    parser.add_argument("--warmup-frames", type=int, default=30)
    parser.add_argument(
        "--count",
        type=int,
        choices=range(1, 101),
        help="自动采集指定张数，不等待键盘输入（用于自动化测试）",
    )
    parser.add_argument(
        "--no-deploy",
        action="store_true",
        help="不自动同步 calibration_capture.py（仅用于已确认版本一致时）",
    )
    parser.add_argument(
        "--fixed-board",
        action="store_true",
        help="仅供外部固定相机：相机和标定板均不得移动",
    )
    parser.add_argument(
        "--allow-fixed-camera-model",
        action="store_true",
        help="确认使用另一个真正固定在机器人外部的相机",
    )
    parser.add_argument(
        "--eye-in-hand",
        action="store_true",
        help="末端相机单姿态模式；要求 --count 1 和 --joints",
    )
    parser.add_argument(
        "--joints",
        nargs=6,
        type=float,
        metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
        help="Eye-in-Hand 拍照时同步读取的六轴角（度）",
    )
    return parser


def main() -> int:
    parser = build_parser()
    arguments = parser.parse_args()
    try:
        return run_session(arguments)
    except ValueError as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
