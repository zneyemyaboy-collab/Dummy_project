#!/usr/bin/env python3
"""Stage the explicitly armed boot.py in a safe, unarmed state."""

from __future__ import annotations

import ast
import hashlib
import re
from pathlib import Path

import serial

from upload_canmv_files import (
    BAUDRATE,
    command,
    enter_friendly_repl,
    find_k230_port,
    upload,
)


REMOTE_PATH = "/sdcard/boot.py"
ARM_PATH = "/sdcard/dummy_rgb_test.armed"
CONSUMED_PATH = "/sdcard/dummy_rgb_test.consumed"


def remote_digest(port: serial.Serial, path: str) -> bytes | None:
    filename = path.rsplit("/", 1)[-1]
    response = command(
        port,
        "import os,hashlib; "
        f"print('REMOTE_FILE=',list(hashlib.sha256(open({path!r},'rb').read()).digest()) "
        f"if {filename!r} in os.listdir('/sdcard') else None)",
        timeout=10.0,
    ).decode("utf-8", "replace")
    if "REMOTE_FILE= None" in response:
        return None
    match = re.search(r"REMOTE_FILE=\s*(\[[^\]]+\])", response)
    if not match:
        raise RuntimeError(f"could not inspect {path}: {response}")
    return bytes(ast.literal_eval(match.group(1)))


def main() -> None:
    project_root = Path(__file__).resolve().parents[1]
    source_path = project_root / "canmv" / "boot.py"
    local_digest = hashlib.sha256(source_path.read_bytes()).digest()
    port_name = find_k230_port()

    with serial.Serial(
        port_name,
        BAUDRATE,
        timeout=0.1,
        write_timeout=2.0,
    ) as port:
        port.dtr = True
        port.rts = True
        enter_friendly_repl(port)
        existing_digest = remote_digest(port, REMOTE_PATH)
        if existing_digest is not None and existing_digest != local_digest:
            raise RuntimeError("refusing to overwrite an existing /sdcard/boot.py")
        if existing_digest is None:
            upload(port, source_path, REMOTE_PATH)
        else:
            print("BOOT_ONE_SHOT_ALREADY_STAGED")

        arm_name = ARM_PATH.rsplit("/", 1)[-1]
        consumed_name = CONSUMED_PATH.rsplit("/", 1)[-1]
        response = command(
            port,
            "import os; "
            "names=os.listdir('/sdcard'); "
            f"print('ARM_PRESENT=',{arm_name!r} in names); "
            f"print('CONSUMED_PRESENT=',{consumed_name!r} in names)",
        ).decode("utf-8", "replace")
        if ("ARM_PRESENT= False" not in response or
                "CONSUMED_PRESENT= False" not in response):
            raise RuntimeError(f"one-shot state is not safely unarmed: {response}")
        print(response.strip())

        if remote_digest(port, REMOTE_PATH) != local_digest:
            raise RuntimeError("boot.py digest verification failed")

    print(
        f"BOOT_STAGE_SAFE_UNARMED port={port_name} sha256={local_digest.hex()} "
        "real_usb_commands_sent=0"
    )


if __name__ == "__main__":
    main()
