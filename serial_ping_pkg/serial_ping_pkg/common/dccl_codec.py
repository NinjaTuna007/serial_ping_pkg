"""DCCL encode/decode plus a CRC-8 trailer for NM3 payloads.

Schema lives in ``serial_ping_pkg/proto/dccl_acoustic.proto``. This module is the
only place nodes should touch ``libdccl``. Transmit/receive logic fills a dict
(or protobuf), calls ``pack`` / ``unpack``, and writes the bytes.

Wire layout (after the Teensy timestamp envelope)::

    <dccl bytes, first byte is the message id> <crc8>

CRC-8 is CRC-8-ATM / ITU-T I.432.1 (poly 0x07, init 0x00). DCCL itself does
not checksum; the extra byte is so a flipped bit in a packed field is dropped
instead of becoming a plausible lat.

Private DCCL ids 124-127 (one-byte). 124 = BeaconTelemetry, 125 = Pose,
126 = Command.
"""

from __future__ import annotations

import ctypes
import math
import os
import sys
from pathlib import Path
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from google.protobuf.message import Message

# ---------------------------------------------------------------------------
# libdccl is not on Ubuntu's default PYTHONPATH / ld path. A user-local prefix
# from the GobySoft debs lives at ~/.local/opt/dccl4 (see journal). System
# python3-dccl4 works too if it is already installed.
# ---------------------------------------------------------------------------

_DCCL4_PREFIX = os.environ.get(
    'DCCL4_PREFIX', os.path.expanduser('~/.local/opt/dccl4'))


# The libdccl module once _ensure_dccl has imported it (no type stubs, hence Any).
dccl: Any = None
_PREFIX = Path(_DCCL4_PREFIX)


def _ensure_dccl() -> None:
    """Import libdccl on first pack/unpack. ASCII codec never calls this."""
    global dccl
    if dccl is not None:
        return
    prefix = Path(_DCCL4_PREFIX)
    libdir = prefix / 'usr' / 'lib' / 'x86_64-linux-gnu'
    pydir = prefix / 'usr' / 'lib' / 'python3' / 'dist-packages'
    if pydir.is_dir() and str(pydir) not in sys.path:
        sys.path.insert(0, str(pydir))
    if libdir.is_dir():
        # The extension module links libdccl; preload so we don't need
        # LD_LIBRARY_PATH in every launch file.
        for name in ('libcrypto++.so.8', 'libdccl.so.31'):
            so = libdir / name
            if so.is_file():
                ctypes.CDLL(str(so), mode=ctypes.RTLD_GLOBAL)
    import dccl as _dccl  # after path + CDLL
    # python3-dccl4 ships dccl/option_extensions_pb2.py from protoc 3.12. The
    # default protobuf 4.x engine (upb) refuses that file ("Descriptors cannot
    # be created directly"), and dccl_acoustic_pb2 imports it. Register a copy
    # regenerated with protoc 25 from the same descriptor before anything
    # imports the packaged one, so PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python
    # is not needed.
    if 'dccl.option_extensions_pb2' not in sys.modules:
        from serial_ping_pkg.common import dccl_option_extensions_pb2 as _opts
        sys.modules['dccl.option_extensions_pb2'] = _opts
        _dccl.option_extensions_pb2 = _opts
    dccl = _dccl


# CRC-8-ATM / ITU-T I.432.1
_CRC8_POLY = 0x07
_CRC8_INIT = 0x00


def crc8_atm(data: bytes) -> int:
    """CRC-8-ATM (poly 0x07, init 0x00, no reflect, xorout 0)."""
    crc = _CRC8_INIT
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ _CRC8_POLY) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def _proto_path() -> Path:
    here = Path(__file__).resolve()
    # .../serial_ping_pkg/serial_ping_pkg/common/dccl_codec.py -> ament pkg proto/
    src = here.parents[2] / 'proto' / 'dccl_acoustic.proto'
    if src.is_file():
        return src
    try:
        from ament_index_python.packages import get_package_share_directory
        share = (
            Path(get_package_share_directory('serial_ping_pkg'))
            / 'proto' / 'dccl_acoustic.proto')
        if share.is_file():
            return share
    except Exception:
        pass
    raise FileNotFoundError(
        'dccl_acoustic.proto not found in source tree or share/')


# libdccl's Codec has no Python type stubs, hence Any.
_CODEC: Any = None


def _codec() -> Any:
    global _CODEC
    if _CODEC is not None:
        return _CODEC
    _ensure_dccl()
    # Generated stubs must be imported before decode. libdccl looks up the
    # Python class by name; encode-only callers (pack_pose / beacon TX) already
    # import them, but a follower that only unpacks does not.
    from serial_ping_pkg.common import dccl_acoustic_pb2 as _pb  # noqa: F401
    for candidate in (_PREFIX / 'usr' / 'include', Path('/usr/include')):
        if (candidate / 'dccl' / 'option_extensions.proto').is_file():
            dccl.addProtoIncludePath(str(candidate))
            break
    proto = _proto_path().resolve()
    dccl.addProtoIncludePath(str(proto.parent))
    dccl.loadProtoFile(str(proto))
    codec = dccl.Codec()
    codec.load('BeaconTelemetry')
    codec.load('Pose')
    codec.load('Command')
    _CODEC = codec
    return _CODEC


def pack(msg: Message) -> bytes:
    """Encode a protobuf message and append CRC-8. Returns ``bytes``."""
    encoded = _codec().encode(msg)
    if isinstance(encoded, str):
        encoded = encoded.encode('latin-1')
    else:
        encoded = bytes(encoded)
    return encoded + bytes([crc8_atm(encoded)])


# The depth fields' range in proto/dccl_acoustic.proto (Pose and BeaconTelemetry).
_DEPTH_MIN_M = 0.0
_DEPTH_MAX_M = 3000.0


def _depth_in_field(depth: float | None) -> float | None:
    """``depth`` clamped into the DCCL depth field, or None to leave the field out.

    A reading outside the field (a surfaced sensor's -0.3 m) would make the
    whole pack fail and stop the broadcast, so it is clamped. NaN and infinity
    are no depth at all, and the clamp would let NaN through, so they are None.
    """
    if depth is None:
        return None
    depth_m = float(depth)
    if not math.isfinite(depth_m):
        return None
    return min(_DEPTH_MAX_M, max(_DEPTH_MIN_M, depth_m))


def pack_pose(lat: float, lon: float, depth: float | None = None) -> bytes:
    """Encode a ``Pose`` (id 125) plus CRC-8. Depth is clamped into its field, and omitted unless given."""
    _ensure_dccl()
    from serial_ping_pkg.common import dccl_acoustic_pb2 as pb
    msg = pb.Pose(lat=float(lat), lon=float(lon))
    depth_m = _depth_in_field(depth)
    if depth_m is not None:
        msg.depth = depth_m
    return pack(msg)


def unpack(blob: bytes | bytearray | memoryview) -> Message:
    """Split CRC-8, verify, DCCL-decode. Returns a protobuf message.

    Raises ``ValueError`` on a short blob or CRC mismatch.
    """
    raw = bytes(blob)
    if len(raw) < 2:
        raise ValueError('DCCL blob too short')
    body, got = raw[:-1], raw[-1]
    expect = crc8_atm(body)
    if got != expect:
        raise ValueError(f'CRC-8 mismatch (got 0x{got:02x}, expect 0x{expect:02x})')
    return _codec().decode(body)
