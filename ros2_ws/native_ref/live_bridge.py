#!/usr/bin/env python3
"""Production launcher bridging Windows live_feed.py to local Ubuntu VM ROS 2."""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
LIVE_FEED_PATH = SCRIPT_DIR / "live_feed.py"
WATCH_REF_DIR = SCRIPT_DIR.parent / "migration_20261230"

if str(WATCH_REF_DIR) not in sys.path:
    sys.path.insert(0, str(WATCH_REF_DIR))

from watch_ref import ENV, SSH  # noqa: E402

PREFLIGHT_TIMEOUT_S = 30.0
OVERHEAD_TIMEOUT_S = 70.0
STOP_GRACE_S = 20.0
DRAIN_GRACE_S = 15.0
FEED_CLEANUP_GRACE_S = 30.0
POLL_INTERVAL_S = 0.1
REMOTE_NODE_MODULE = "dummy_driver.camera_live"
DEFAULT_WRIST_TRANSPORT = "udp"
VALID_WRIST_TRANSPORTS = ("udp", "tcp", "usb")
DEFAULT_WRIST_UDP_QUALITY = 25
VALID_WRIST_QUALITIES = (25, 30, 35, 40, 45)


def parse_seconds(raw: str) -> int:
    try:
        value = int(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("seconds must be an integer") from exc
    if not 1 <= value <= 60:
        raise argparse.ArgumentTypeError("seconds must be between 1 and 60")
    return value


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Bridge Windows live_feed.py observation stream to local VM ROS 2 camera_live.",
    )
    parser.add_argument(
        "--live",
        action="store_true",
        help="Explicitly enable live capture and ROS 2 bridging (default does not touch devices).",
    )
    parser.add_argument(
        "--seconds",
        type=parse_seconds,
        default=15,
        help="Capture duration in seconds (integer 1..60, default 15).",
    )
    parser.add_argument(
        "--observe-stationary-enabled",
        action="store_true",
        default=False,
        help="Explicitly forward --observe-stationary-enabled to live_feed.py.",
    )
    parser.add_argument(
        "--wrist-skip",
        type=int,
        choices=(1, 2, 3),
        default=1,
        help="Wrist camera frame skip factor forwarded to live_feed.py (1, 2, or 3; default 1).",
    )
    parser.add_argument(
        "--wrist-transport",
        choices=VALID_WRIST_TRANSPORTS,
        default=DEFAULT_WRIST_TRANSPORT,
        help="Wrist camera transport mode forwarded to live_feed.py (udp, tcp, or usb; default udp; usb requires dual USB OTG ports with no WiFi fallback).",
    )
    parser.add_argument(
        "--wrist-quality",
        type=int,
        choices=VALID_WRIST_QUALITIES,
        default=None,
        help="Wrist camera JPEG quality forwarded to live_feed.py for UDP mode only (25, 30, 35, 40, or 45; default 25 for UDP; disallowed for TCP and USB).",
    )
    parser.add_argument("--wire-format", choices=("auto", "binary", "json"), default="auto",
                        help="Use raw JPEG blocks for dual USB, JSONL for earlier streaming modes.")
    parser.add_argument("--exact-pairing", action="store_true",
                        help="Wait for the next candidate even with stable 30 Hz timing.")
    return parser


def _remote_shell_cmd(command: str) -> list[str]:
    prefix = ENV.strip()
    return [*SSH, f"{prefix} {command}"]


def preflight_remote_node(*, binary: bool = False) -> bool:
    check = f"import {REMOTE_NODE_MODULE} as node"
    if binary:
        check += "; import sys; sys.exit(0 if node.live_wire.END.startswith(b'DOB1') else 2)"
    cmd = _remote_shell_cmd(f'python3 -c "{check}"')
    try:
        result = subprocess.run(
            cmd,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=PREFLIGHT_TIMEOUT_S,
            shell=False,
        )
    except subprocess.TimeoutExpired:
        print("[live_bridge] preflight timed out checking remote ROS 2 node.", file=sys.stderr)
        return False
    except OSError as exc:
        print(f"[live_bridge] preflight failed to invoke ssh: {exc}", file=sys.stderr)
        return False

    if result.returncode != 0:
        print(
            f"[live_bridge] preflight failed (rc={result.returncode}).",
            file=sys.stderr,
        )
        return False
    return True


def _stop_feed_process(proc: subprocess.Popen[bytes] | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.wait(timeout=FEED_CLEANUP_GRACE_S)
    except subprocess.TimeoutExpired:
        print(
            f"[live_bridge] collector still running after {int(FEED_CLEANUP_GRACE_S)}s grace; "
            "skipping forced kill to allow cleanup.",
            file=sys.stderr,
        )


def _stop_ssh_process(proc: subprocess.Popen[bytes] | None, wait_first: float = 0.0) -> None:
    if proc is None or proc.poll() is not None:
        return
    if wait_first > 0:
        try:
            proc.wait(timeout=wait_first)
            return
        except subprocess.TimeoutExpired:
            pass
    if proc.poll() is None:
        try:
            proc.terminate()
            proc.wait(timeout=STOP_GRACE_S)
            return
        except (OSError, subprocess.TimeoutExpired):
            pass
    if proc.poll() is None:
        try:
            proc.kill()
            proc.wait(timeout=2.0)
        except (OSError, subprocess.TimeoutExpired):
            pass


def run_bridge(
    seconds: int,
    observe_stationary_enabled: bool,
    wrist_skip: int = 1,
    wrist_transport: str = DEFAULT_WRIST_TRANSPORT,
    wrist_quality: int | None = None,
    wire_format: str = "auto",
    exact_pairing: bool = False,
) -> int:
    if wrist_transport not in VALID_WRIST_TRANSPORTS:
        print(f"[live_bridge] invalid wrist_transport: {wrist_transport}", file=sys.stderr)
        return 1

    if wrist_quality is not None:
        if type(wrist_quality) is not int or wrist_quality not in VALID_WRIST_QUALITIES:
            print(f"[live_bridge] invalid wrist_quality: {wrist_quality}", file=sys.stderr)
            return 1
        if wrist_transport != "udp":
            print("[live_bridge] wrist_quality is only supported with wrist_transport=udp", file=sys.stderr)
            return 1

    resolved_quality = (
        wrist_quality
        if wrist_quality is not None
        else (DEFAULT_WRIST_UDP_QUALITY if wrist_transport == "udp" else None)
    )

    if not LIVE_FEED_PATH.is_file():
        print(f"[live_bridge] collector not found: {LIVE_FEED_PATH}", file=sys.stderr)
        return 1

    if wire_format not in ("auto", "binary", "json"):
        return 1
    binary = wire_format == "binary" or (wire_format == "auto" and wrist_transport == "usb")
    if not preflight_remote_node(binary=binary):
        return 1

    feed_cmd = [
        sys.executable,
        "-X",
        "utf8",
        "-u",
        str(LIVE_FEED_PATH),
        "--live",
        "--seconds",
        str(seconds),
        "--wrist-skip",
        str(wrist_skip),
        "--wrist-transport",
        wrist_transport,
    ]
    if resolved_quality is not None:
        feed_cmd.extend(["--wrist-quality", str(resolved_quality)])
    if observe_stationary_enabled:
        feed_cmd.append("--observe-stationary-enabled")

    remote = f"python3 -u -m {REMOTE_NODE_MODULE}"
    if binary:
        feed_cmd.extend(["--wire-format", "binary"])
        remote += " --ros-args -p wire_format:=binary"
        if wrist_transport == "usb" and not exact_pairing:
            remote += " -p early_skew_ms:=14.0"
    ssh_cmd = _remote_shell_cmd(remote)
    creationflags = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)

    feed_proc: subprocess.Popen[bytes] | None = None
    ssh_proc: subprocess.Popen[bytes] | None = None
    interrupted = False
    timed_out = False
    receiver_exited_early = False

    try:
        feed_proc = subprocess.Popen(
            feed_cmd,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=None,
            shell=False,
            creationflags=creationflags,
        )
        assert feed_proc.stdout is not None
        try:
            ssh_proc = subprocess.Popen(
                ssh_cmd,
                stdin=feed_proc.stdout,
                stdout=None,
                stderr=None,
                shell=False,
            )
        finally:
            # Close parent's read-end reference so data flows directly over the OS pipe
            # and broken pipe propagates immediately if ssh_proc exits early.
            feed_proc.stdout.close()

        deadline = time.monotonic() + float(seconds) + OVERHEAD_TIMEOUT_S

        while True:
            feed_rc = feed_proc.poll()
            ssh_rc = ssh_proc.poll()

            if ssh_rc is not None and feed_rc is None:
                receiver_exited_early = True
                print(
                    f"[live_bridge] remote receiver exited early (rc={ssh_rc}); waiting for collector cleanup.",
                    file=sys.stderr,
                )
                break

            if feed_rc is not None:
                _stop_ssh_process(ssh_proc, wait_first=DRAIN_GRACE_S)
                break

            if time.monotonic() >= deadline:
                timed_out = True
                print("[live_bridge] bridge timed out; closing receiver and waiting for collector cleanup.", file=sys.stderr)
                break

            time.sleep(POLL_INTERVAL_S)

    except KeyboardInterrupt:
        interrupted = True
        print("[live_bridge] interrupted by Ctrl+C; closing receiver and waiting for collector cleanup.", file=sys.stderr)
    except OSError as exc:
        print(f"[live_bridge] failed to launch process: {exc}", file=sys.stderr)
        return 1
    finally:
        _stop_ssh_process(ssh_proc)
        _stop_feed_process(feed_proc)

    if interrupted:
        return 130
    if timed_out:
        return 124
    if receiver_exited_early:
        return ssh_proc.returncode if (ssh_proc and ssh_proc.returncode) else 1

    feed_rc = feed_proc.returncode if feed_proc is not None else 1
    ssh_rc = ssh_proc.returncode if ssh_proc is not None else 1
    if feed_rc != 0:
        print(f"[live_bridge] collector exited with non-zero status: {feed_rc}", file=sys.stderr)
        return feed_rc
    if ssh_rc != 0:
        print(f"[live_bridge] remote receiver exited with non-zero status: {ssh_rc}", file=sys.stderr)
        return ssh_rc
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.wrist_transport == "usb" and args.wrist_quality is not None:
        print("[live_bridge] wrist_quality is only supported with wrist_transport=udp", file=sys.stderr)
        return 1

    if not args.live:
        print(
            "[live_bridge] dry-run: no devices touched. Pass --live to start capture and ROS 2 bridge.",
            file=sys.stderr,
        )
        return 0

    return run_bridge(
        seconds=args.seconds,
        observe_stationary_enabled=args.observe_stationary_enabled,
        wrist_skip=args.wrist_skip,
        wrist_transport=args.wrist_transport,
        wrist_quality=args.wrist_quality,
        wire_format=args.wire_format,
        exact_pairing=args.exact_pairing,
    )


if __name__ == "__main__":
    raise SystemExit(main())
