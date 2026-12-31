"""Framing for a bounded, read-only observation stream on the existing SSH pipe.

Each record is magic, metadata length, body length (network order), UTF-8 JSON
metadata and optional original JPEG. No pickle, compression or remote commands.
The zero/zero header seals the batch before the cameras start shutting down.
"""
from __future__ import annotations

import json
import struct

_HEADER = struct.Struct('!4sII')
_MAGIC = b'DOB1'
MAX_META = 4096
MAX_BODY = 512 * 1024
END = _HEADER.pack(_MAGIC, 0, 0)
CAMERAS = ('cam_top', 'cam_wrist')


class WireError(ValueError):
    """Never attach the source data to a diagnostic."""


def _validate(meta, size):
    if not isinstance(meta, dict) or 'jpeg_bytes' in meta or 'jpeg_b64' in meta:
        raise WireError('invalid metadata')
    name = meta.get('name')
    if name not in (*CAMERAS, 'joints') or (name in CAMERAS) != bool(size):
        raise WireError('record type or body length mismatch')


def encode_block(record, jpeg=b''):
    if not isinstance(jpeg, bytes) or len(jpeg) > MAX_BODY:
        raise WireError('invalid body')
    _validate(record, len(jpeg))
    meta = json.dumps(record, separators=(',', ':'), allow_nan=False).encode('utf8')
    if len(meta) > MAX_META:
        raise WireError('metadata too large')
    return _HEADER.pack(_MAGIC, len(meta), len(jpeg)) + meta + jpeg


def _read(stream, size):
    data = stream.read(size)
    if not data:
        raise WireError('unexpected end of input')
    if len(data) == size:
        return data
    buf = bytearray(data)
    while len(buf) < size:
        chunk = stream.read(size - len(buf))
        if not chunk:
            raise WireError('truncated record')
        buf.extend(chunk)
    return bytes(buf)


def blocks(stream):
    """Yield one dict per record, then None exactly once on a clean boundary."""
    while True:
        magic, n, size = _HEADER.unpack(_read(stream, _HEADER.size))
        if magic != _MAGIC or n > MAX_META or size > MAX_BODY:
            raise WireError('invalid block header')
        if n == size == 0:
            yield None
            # A second stream on this session must not reuse its old clocks.
            if stream.read(1):
                raise WireError('trailing data')
            return
        if not n:
            raise WireError('missing metadata')
        try:
            obj = json.loads(_read(stream, n))
        except (ValueError, UnicodeError, RecursionError):
            raise WireError('invalid metadata') from None
        _validate(obj, size)
        if size:
            obj['jpeg_bytes'] = _read(stream, size)
        yield obj
