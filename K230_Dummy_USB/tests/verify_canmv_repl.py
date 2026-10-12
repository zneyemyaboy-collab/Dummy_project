#!/usr/bin/env python3
"""Query a single connected CanMV K230 REPL without touching Dummy USB."""

import time

import serial
from serial.tools import list_ports


CANMV_VID = 0x1209
CANMV_PID = 0xABD1


def read_for(port: serial.Serial, seconds: float) -> bytes:
    deadline = time.monotonic() + seconds
    chunks = []
    while time.monotonic() < deadline:
        data = port.read(port.in_waiting or 1)
        if data:
            chunks.append(data)
        else:
            time.sleep(0.05)
    return b"".join(chunks)


def main() -> None:
    matches = [
        item.device
        for item in list_ports.comports()
        if item.vid == CANMV_VID and item.pid == CANMV_PID
    ]
    if len(matches) != 1:
        raise RuntimeError(f"expected exactly one CanMV K230 serial port, got {matches}")

    with serial.Serial(matches[0], 2_000_000, timeout=0.1, write_timeout=1) as port:
        port.reset_input_buffer()
        port.dtr = True
        port.rts = True
        port.write(b"\x03\x03\x02\r\n")
        port.flush()
        first = read_for(port, 1.5)

        command = (
            b"import sys,os; "
            b"print('VERIFY_SYS_VERSION=',sys.version); "
            b"print('VERIFY_IMPLEMENTATION=',sys.implementation); "
            b"print('VERIFY_UNAME=',os.uname())\r\n"
        )
        port.write(command)
        port.flush()
        second = read_for(port, 3.0)

    print(f"PORT={matches[0]}")
    print((first + second).decode("utf-8", "replace"))


if __name__ == "__main__":
    main()
