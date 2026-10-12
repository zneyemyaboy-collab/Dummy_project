"""Structured request/result envelope for the CanMV friendly REPL.

This module does not parse or evaluate user text.  The PC CLI passes an already
constructed callable, and this wrapper only assigns a request id and reports
its lifecycle.  It never runs at boot and never initiates robot motion.
"""

try:
    import ujson as json
except ImportError:
    import json


PROTOCOL_VERSION = 1
FRAME_PREFIX = "@@DCLI "
MAX_TEXT = 240


def _safe_text(value, limit=MAX_TEXT):
    text = str(value).replace("\r", " ").replace("\n", " ")
    if len(text) > limit:
        text = text[:limit - 3] + "..."
    return text


def _emit(phase, request_id=None, label=None, **fields):
    payload = {
        "version": PROTOCOL_VERSION,
        "phase": str(phase),
    }
    if request_id is not None:
        payload["id"] = int(request_id)
    if label is not None:
        payload["label"] = _safe_text(label, 80)
    for key in fields:
        payload[str(key)] = _safe_text(fields[key])
    print(FRAME_PREFIX + json.dumps(payload))


def hello():
    """Announce structured result support without touching Dummy hardware."""

    _emit(
        "HELLO",
        capabilities="request_id,started,returned,error",
    )


def run(request_id, label, operation):
    """Run one trusted callable and emit machine-readable lifecycle frames.

    ``None`` is always returned so the friendly REPL does not print a second,
    uncorrelated representation of the result.
    """

    request_id = int(request_id)
    label = _safe_text(label, 80)
    _emit("STARTED", request_id, label)
    try:
        result = operation()
    except Exception as error:
        _emit(
            "ERROR",
            request_id,
            label,
            error_type=error.__class__.__name__,
            message=str(error),
        )
        return None
    _emit("RETURNED", request_id, label, result=repr(result))
    return None

