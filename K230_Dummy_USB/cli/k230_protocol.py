"""Encoding and parsing for the optional structured K230 REPL envelope."""

from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Any, Dict, Optional


PROTOCOL_VERSION = 1
FRAME_PREFIX = "@@DCLI "
TRUSTED_PAYLOAD_PREFIXES = (
    "import dummy_controller as dc;",
    "import local_gripper as grip;",
    "import vision_service as vs;",
    "import tcp_calibration as tc;",
)


@dataclass(frozen=True)
class RpcFrame:
    phase: str
    request_id: Optional[int]
    label: str
    data: Dict[str, Any]


class K230RpcProtocol:
    """Build calls without eval/exec and parse tagged JSON responses."""

    @staticmethod
    def handshake_source() -> str:
        unavailable = (
            '@@DCLI {"version":1,"phase":"UNAVAILABLE",'
            '"message":"cli_rpc.py not installed"}')
        return (
            "import os; "
            "_dcli_rpc_available='cli_rpc.py' in os.listdir('/sdcard'); "
            "__import__('cli_rpc').hello() if _dcli_rpc_available else "
            "print(%r)" % unavailable
        )

    @staticmethod
    def wrap_call(request_id: int, label: str,
                  legacy_payload: str) -> Optional[str]:
        """Wrap only trusted parser output; raw ``py`` remains legacy mode."""

        payload = str(legacy_payload).strip()
        if not payload.startswith(TRUSTED_PAYLOAD_PREFIXES):
            return None
        if "\r" in payload or "\n" in payload or ";" not in payload:
            return None
        imports, expression = payload.rsplit(";", 1)
        expression = expression.strip()
        if not expression:
            return None
        safe_label = str(label).replace("\r", " ").replace("\n", " ")[:80]
        return (
            "%s; import cli_rpc as _dcli; "
            "_dcli.run(%d, %r, lambda: (%s))" %
            (imports, int(request_id), safe_label, expression)
        )

    @staticmethod
    def parse_line(line: str) -> Optional[RpcFrame]:
        text = str(line)
        marker = text.find(FRAME_PREFIX)
        if marker < 0:
            return None
        payload_text = text[marker + len(FRAME_PREFIX):].strip()
        try:
            payload = json.loads(payload_text)
        except (TypeError, ValueError, json.JSONDecodeError):
            return None
        if not isinstance(payload, dict):
            return None
        if payload.get("version") != PROTOCOL_VERSION:
            return None
        phase = payload.get("phase")
        if not isinstance(phase, str):
            return None
        request_id = payload.get("id")
        if request_id is not None:
            try:
                request_id = int(request_id)
            except (TypeError, ValueError):
                return None
        return RpcFrame(
            phase=phase.upper(),
            request_id=request_id,
            label=str(payload.get("label", "")),
            data=payload,
        )
