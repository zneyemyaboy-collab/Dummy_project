#!/usr/bin/env python3
"""Upload the Dummy monitor and manually started vision integration."""

from __future__ import annotations

import ast
import argparse
import hashlib
import re
import time
from pathlib import Path

import serial
from serial.tools import list_ports


CANMV_VID = 0x1209
CANMV_PID = 0xABD1
BAUDRATE = 115_200
PROMPT = b">>> "
CHUNK_SIZE = 192
SERIAL_WRITE_CHUNK = 32
SERIAL_WRITE_DELAY_S = 0.003


def find_k230_port(explicit_port: str | None = None) -> str:
    available = [item.device for item in list_ports.comports()]
    if explicit_port is not None:
        if explicit_port not in available:
            raise RuntimeError(
                f"requested port {explicit_port!r} is not present; available={available}"
            )
        return explicit_port
    matches = [
        item.device
        for item in list_ports.comports()
        if item.vid == CANMV_VID and item.pid == CANMV_PID
    ]
    if len(matches) != 1:
        raise RuntimeError(
            "could not identify exactly one legacy CanMV USB REPL; "
            f"matches={matches}, available={available}. Pass --port COM11 for UART3."
        )
    return matches[0]


def read_until(port: serial.Serial, marker: bytes, timeout: float = 5.0) -> bytes:
    deadline = time.monotonic() + timeout
    data = bytearray()
    while time.monotonic() < deadline:
        chunk = port.read(port.in_waiting or 1)
        if chunk:
            data.extend(chunk)
            # 后台控制器会在提示符后继续输出心跳；因此提示符不一定位于
            # 响应末尾。上传命令本身采用 repr/exec，不会把裸提示符作为
            # 可执行输出，所以遇到提示符即可返回，后续由 drain_input 清理。
            if marker in data:
                return bytes(data)
        else:
            time.sleep(0.02)
    raise TimeoutError(f"timed out waiting for {marker!r}; received {bytes(data)!r}")


def drain_input(port: serial.Serial, quiet_seconds: float = 0.15) -> bytes:
    """Drain stale REPL banners/prompts until the serial input stays quiet."""
    data = bytearray()
    quiet_deadline = time.monotonic() + quiet_seconds
    while time.monotonic() < quiet_deadline:
        waiting = port.in_waiting
        if waiting:
            data.extend(port.read(waiting))
            quiet_deadline = time.monotonic() + quiet_seconds
        else:
            time.sleep(0.02)
    return bytes(data)


def enter_friendly_repl(port: serial.Serial) -> None:
    port.reset_input_buffer()
    port.write(b"\x03\x03\x02\r\n")
    port.flush()
    read_until(port, PROMPT, timeout=8.0)
    drain_input(port)


def write_paced(port: serial.Serial, payload: bytes) -> None:
    """Avoid overflowing the UART3 REPL line receiver with one large burst."""
    for offset in range(0, len(payload), SERIAL_WRITE_CHUNK):
        port.write(payload[offset:offset + SERIAL_WRITE_CHUNK])
        port.flush()
        if offset + SERIAL_WRITE_CHUNK < len(payload):
            time.sleep(SERIAL_WRITE_DELAY_S)


def command(port: serial.Serial, source: str, timeout: float = 30.0) -> bytes:
    drain_input(port)
    write_paced(port, source.encode("ascii") + b"\r\n")
    response = read_until(port, PROMPT, timeout=timeout)
    if b"Traceback (most recent call last)" in response:
        raise RuntimeError(response.decode("utf-8", "replace"))
    return response


def upload(port: serial.Serial, source_path: Path, remote_path: str) -> None:
    if not remote_path.startswith("/sdcard/"):
        raise ValueError(f"remote path must stay under /sdcard: {remote_path}")

    payload = source_path.read_bytes()
    local_digest = hashlib.sha256(payload).digest()

    remote_name = remote_path.rsplit("/", 1)[-1]
    existing_response = command(
        port,
        "import os,hashlib; "
        f"_target_exists={remote_name!r} in os.listdir('/sdcard'); "
        f"_target_file=open({remote_path!r},'rb') if _target_exists else None; "
        "_target_data=_target_file.read() if _target_exists else b''; "
        "_target_file.close() if _target_exists else None; "
        "print('TARGET_DIGEST=',list(hashlib.sha256(_target_data).digest()) "
        "if _target_exists else None); "
        "del _target_exists,_target_file,_target_data",
        timeout=30.0,
    ).decode("utf-8", "replace")
    existing_match = re.search(
        r"TARGET_DIGEST=\s*(\[[^\]]+\])", existing_response)
    if (existing_match and
            bytes(ast.literal_eval(existing_match.group(1))) == local_digest):
        print(
            f"ALREADY_CURRENT {source_path.name} -> {remote_path} "
            f"bytes={len(payload)} sha256={local_digest.hex()}"
        )
        return

    staging_path = "/sdcard/_new_" + remote_name
    staging_name = staging_path.rsplit("/", 1)[-1]
    previous_path = "/sdcard/_old_" + remote_name
    previous_name = previous_path.rsplit("/", 1)[-1]
    command(
        port,
        "import os,gc; gc.collect(); "
        f"os.remove({staging_path!r}) if {staging_name!r} in os.listdir('/sdcard') else None",
    )
    command(port, f"_upload_file=open({staging_path!r},'wb')")
    try:
        for offset in range(0, len(payload), CHUNK_SIZE):
            chunk = payload[offset : offset + CHUNK_SIZE]
            command(port, f"_upload_file.write({chunk!r})")
    finally:
        command(port, "_upload_file.close(); del _upload_file")

    # A controller worker keeps a bound reference to its module instance.  If
    # the module is simply removed from sys.modules during a hot deployment,
    # that old worker survives and a later import can start a second worker.
    # Stop and give it one loop interval to exit before invalidating modules.
    command(
        port,
        "import sys,time; "
        "_old_dc=sys.modules.get('dummy_controller'); "
        "_old_dc.get_controller().stop() if _old_dc is not None else None; "
        "time.sleep_ms(300) if _old_dc is not None else None; "
        "del _old_dc",
        timeout=10.0,
    )
    response = command(
        port,
        "import hashlib; "
        f"_verify_file=open({staging_path!r},'rb'); "
        "_verify_data=_verify_file.read(); _verify_file.close(); "
        "print('REMOTE_DIGEST=',list(hashlib.sha256(_verify_data).digest())); "
        "del _verify_file,_verify_data",
        timeout=30.0,
    ).decode("utf-8", "replace")
    match = re.search(r"REMOTE_DIGEST=\s*(\[[^\]]+\])", response)
    if not match:
        raise RuntimeError(f"board did not return a digest for {remote_path}: {response}")
    remote_digest = bytes(ast.literal_eval(match.group(1)))
    if remote_digest != local_digest:
        raise RuntimeError(
            f"SHA256 mismatch for {staging_path}: "
            f"local={local_digest.hex()} remote={remote_digest.hex()}"
        )

    # RT-Smart may reject unlinking a Python file loaded during this boot.
    # Renaming it is supported, so stage the new bytes first and rotate the
    # old path only after its digest has been verified.
    response = command(
        port,
        "import os,gc,sys; "
        "[sys.modules.pop(_module_name,None) for _module_name in "
        "('rgb_test','dummy_interface','protocol_cache','dummy_robot','dummy_fibre',"
        "'dummy_controller','status_logger','cli_rpc','calibration_teach',"
        "'vision_bridge','vision_geometry','vision_service','calibration_capture','vision_main',"
        "'color_detect','config',"
        "'pca9685','gripper')]; "
        "gc.collect(); names=os.listdir('/sdcard'); "
        f"os.remove({previous_path!r}) if {previous_name!r} in names else None; "
        "names=os.listdir('/sdcard'); "
        f"os.rename({remote_path!r},{previous_path!r}) if {remote_name!r} in names else None; "
        f"os.rename({staging_path!r},{remote_path!r}); "
        f"print('ROTATED=',{remote_name!r} in os.listdir('/sdcard'))",
        timeout=30.0,
    ).decode("utf-8", "replace")
    if "ROTATED= True" not in response:
        raise RuntimeError(f"atomic rotation failed for {remote_path}: {response}")

    response = command(
        port,
        "import hashlib; "
        f"_verify_file=open({remote_path!r},'rb'); "
        "_verify_data=_verify_file.read(); _verify_file.close(); "
        "print('REMOTE_DIGEST=',list(hashlib.sha256(_verify_data).digest())); "
        "del _verify_file,_verify_data",
        timeout=30.0,
    ).decode("utf-8", "replace")
    match = re.search(r"REMOTE_DIGEST=\s*(\[[^\]]+\])", response)
    if not match or bytes(ast.literal_eval(match.group(1))) != local_digest:
        raise RuntimeError(f"final SHA256 verification failed for {remote_path}: {response}")

    print(
        f"UPLOADED {source_path.name} -> {remote_path} "
        f"bytes={len(payload)} sha256={local_digest.hex()}"
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", help="UART3 port, normally COM11")
    parser.add_argument("--baud", type=int, default=BAUDRATE)
    offline_group = parser.add_mutually_exclusive_group()
    offline_group.add_argument(
        "--arm-offline-test", action="store_true",
        help="部署后持久启用脱机动作；每次 K230 上电执行一次")
    offline_group.add_argument(
        "--disable-offline-test", action="store_true",
        help="删除持久脱机动作启用文件；后续上电不再自动运动")
    arguments = parser.parse_args()

    project_root = Path(__file__).resolve().parents[1]
    vision_root = project_root.parent / "K230" / "_Color_Blocks"
    files = (
        (project_root / "canmv" / "status_logger.py", "/sdcard/status_logger.py"),
        (project_root / "canmv" / "cli_rpc.py", "/sdcard/cli_rpc.py"),
        (project_root / "canmv" / "dummy_interface.py", "/sdcard/dummy_interface.py"),
        (project_root / "canmv" / "protocol_cache.py", "/sdcard/protocol_cache.py"),
        (project_root / "canmv" / "dummy_fibre.py", "/sdcard/dummy_fibre.py"),
        (project_root / "canmv" / "dummy_robot.py", "/sdcard/dummy_robot.py"),
        (project_root / "canmv" / "dummy_controller.py", "/sdcard/dummy_controller.py"),
        (project_root / "canmv" / "dummy_kinematics.py", "/sdcard/dummy_kinematics.py"),
        (project_root / "canmv" / "pivot_motion.py", "/sdcard/pivot_motion.py"),
        (project_root / "canmv" / "calibration_teach.py", "/sdcard/calibration_teach.py"),
        (project_root / "canmv" / "vision_geometry.py", "/sdcard/vision_geometry.py"),
        (project_root / "canmv" / "vision_bridge.py", "/sdcard/vision_bridge.py"),
        (project_root / "canmv" / "vision_service.py", "/sdcard/vision_service.py"),
        (project_root / "canmv" / "calibration_capture.py", "/sdcard/calibration_capture.py"),
        (vision_root / "config.py", "/sdcard/config.py"),
        (vision_root / "color_detect.py", "/sdcard/color_detect.py"),
        (vision_root / "pca9685.py", "/sdcard/pca9685.py"),
        (vision_root / "gripper.py", "/sdcard/gripper.py"),
        # Keep the controller's main.py as the safe boot entry. Vision remains
        # a deliberate action through vision_service.start().
        (vision_root / "main.py", "/sdcard/vision_main.py"),
        (project_root / "canmv" / "rgb_test.py", "/sdcard/rgb_test.py"),
        (project_root / "canmv" / "offline_motion_test.py",
         "/sdcard/offline_motion_test.py"),
        (project_root / "canmv" / "offline_motion_autorun.py",
         "/sdcard/offline_motion_autorun.py"),
        (project_root / "canmv" / "main.py", "/sdcard/main.py"),
        # Upload boot.py last so an interrupted deployment keeps the old boot path.
        (project_root / "canmv" / "boot.py", "/sdcard/boot.py"),
    )

    port_name = find_k230_port(arguments.port)
    with serial.Serial(
        port_name,
        arguments.baud,
        timeout=0.1,
        write_timeout=2.0,
    ) as port:
        port.dtr = True
        port.rts = True
        enter_friendly_repl(port)
        for source_path, remote_path in files:
            upload(port, source_path, remote_path)
        if arguments.arm_offline_test:
            command(
                port,
                "open('/sdcard/offline_motion_test.enable','w').write("
                "'authorized by uploader; persistent\\n')",
                timeout=15.0,
            )
            print("ARMED offline_motion_test for every K230 power-on")
        elif arguments.disable_offline_test:
            command(
                port,
                "import os; "
                "os.remove('/sdcard/offline_motion_test.enable') "
                "if 'offline_motion_test.enable' in os.listdir('/sdcard') "
                "else None",
                timeout=15.0,
            )
            print("DISABLED offline_motion_test for future K230 power-ons")
        # Hot deployment stops the old worker before rotating modules. Restore
        # the read-only connection monitor after every successful deployment;
        # controller startup never enables or moves the robot.
        command(
            port,
            "import dummy_controller as dc; print('CONTROLLER_STARTED=',dc.start())",
            timeout=15.0,
        )

    print(f"DEPLOY_OK port={port_name} files={len(files)}")


if __name__ == "__main__":
    main()
