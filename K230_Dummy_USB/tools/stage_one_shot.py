#!/usr/bin/env python3
"""Safely stage the one-shot RGB launcher on one connected CanMV K230."""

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


ACTIVE_PATH = "/sdcard/main.py"
BACKUP_PATH = "/sdcard/main.before_dummy_rgb.py"
USED_PATH = "/sdcard/dummy_rgb_one_shot.used.py"
REPLACEABLE_LAUNCHER_DIGESTS = {
    bytes.fromhex("2c20cf9bd492065807b78c4877d3941d7367c22ab46fdfc6029daeb42e82d9ff"),
}


def remote_digest(port: serial.Serial, path: str) -> bytes | None:
    response = command(
        port,
        "import os,hashlib; "
        f"print('REMOTE_FILE=',list(hashlib.sha256(open({path!r},'rb').read()).digest()) "
        f"if {path.rsplit('/', 1)[-1]!r} in os.listdir('/sdcard') else None)",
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
    launcher_path = project_root / "canmv" / "main.py"
    local_digest = hashlib.sha256(launcher_path.read_bytes()).digest()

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

        active_digest = remote_digest(port, ACTIVE_PATH)
        backup_digest = remote_digest(port, BACKUP_PATH)

        if active_digest == local_digest:
            print("ONE_SHOT_ALREADY_STAGED")
        else:
            if active_digest is not None:
                if active_digest in REPLACEABLE_LAUNCHER_DIGESTS:
                    command(
                        port,
                        "import os; "
                        f"os.remove({USED_PATH!r}) if "
                        f"{USED_PATH.rsplit('/', 1)[-1]!r} in os.listdir('/sdcard') else None; "
                        f"os.rename({ACTIVE_PATH!r},{USED_PATH!r})",
                    )
                    print(f"DISABLED PREVIOUS ONE-SHOT {ACTIVE_PATH} -> {USED_PATH}")
                else:
                    if backup_digest is not None:
                        raise RuntimeError(
                            "refusing to overwrite main.py: both active and backup files exist"
                        )
                    command(port, f"import os; os.rename({ACTIVE_PATH!r},{BACKUP_PATH!r})")
                    print(f"BACKED_UP {ACTIVE_PATH} -> {BACKUP_PATH}")
            upload(port, launcher_path, ACTIVE_PATH)

        verified_digest = remote_digest(port, ACTIVE_PATH)
        if verified_digest != local_digest:
            raise RuntimeError("one-shot launcher digest verification failed")

        response = command(
            port,
            "import os; print('STAGED_FILES=',"
            "[x for x in os.listdir('/sdcard') if x in "
            "('main.py','main.before_dummy_rgb.py','dummy_fibre.py','rgb_test.py')])",
        ).decode("utf-8", "replace")
        print(response.strip())

    print(
        f"STAGE_OK port={port_name} sha256={local_digest.hex()} "
        "real_usb_commands_sent=0"
    )


if __name__ == "__main__":
    main()
