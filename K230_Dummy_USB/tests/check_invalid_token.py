#!/usr/bin/env python3
"""Verify that the production entry point rejects the hardware test token."""

from pathlib import Path
import subprocess
import sys


if len(sys.argv) != 2:
    raise SystemExit("usage: check_invalid_token.py <rgb_test_binary>")

program = Path(sys.argv[1]).resolve()
result = subprocess.run(
    [str(program), "--execute-rgb-test", "WRONG_TOKEN"],
    stdout=subprocess.DEVNULL,
    stderr=subprocess.DEVNULL,
    check=False,
)
if result.returncode == 0:
    raise SystemExit("unsafe: invalid hardware token was accepted")

print("PASS: invalid hardware token rejected")
