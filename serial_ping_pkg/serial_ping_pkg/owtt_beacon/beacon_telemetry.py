"""Beacon telemetry: which fields a broadcast carries, and their DCCL ``BeaconTelemetry`` (id 124) plus CRC-8-ATM.

Application bytes sit after the Teensy timestamp envelope. Beacon and surface
unit both use this encoding.
"""

from collections.abc import Iterable

_FORBIDDEN = (';', '\r', '\n')
_TRIM_ORDER = ('bt', 'speed', 'depth', 'svs')
_DCCL_BT_MAX = 16


def telemetry_fields(enabled_fields: Iterable[str], sent_count: int, position_seed_count: int) -> list[str]:
    """The fields of the beacon's next broadcast, after ``sent_count`` broadcasts so far.

    The enabled fields, plus ``position`` for the first ``position_seed_count``
    broadcasts: the inference node needs the beacon's own GPS early to lock the
    right one of the two mirror fixes, and drops back to the cheaper packet after.
    """
    fields = list(enabled_fields)
    if sent_count < position_seed_count and 'position' not in fields:
        fields.append('position')
    return fields


def sanitize(text: object) -> str:
    """Strip delimiter characters from a free-text value (e.g. the bt tip)."""
    s = str(text)
    for ch in _FORBIDDEN:
        s = s.replace(ch, ' ')
    return s.strip()


def _encode_dccl(
    enabled_fields: Iterable[str],
    position: tuple[float, float] | None,
    depth: float | None,
    svs: float | None,
    speed: float | None,
    bt: str | None,
    max_bt_len: int,
    max_payload_len: int,
) -> bytes:
    from serial_ping_pkg.common.dccl_codec import _depth_in_field, _ensure_dccl, pack
    _ensure_dccl()
    from serial_ping_pkg.common import dccl_acoustic_pb2 as acoustic_pb2

    max_bt_len = min(int(max_bt_len), _DCCL_BT_MAX)
    enabled = set(enabled_fields)
    tokens = {
        'position': position,
        'depth': depth,
        'svs': svs,
        'speed': speed,
        'bt': bt,
    }

    def build(toks: dict[str, object]) -> bytes:
        msg = acoustic_pb2.BeaconTelemetry()
        if 'position' in enabled and toks.get('position') is not None:
            lat, lon = toks['position']
            msg.lat = float(lat)
            msg.lon = float(lon)
        depth_m = _depth_in_field(toks.get('depth')) if 'depth' in enabled else None
        if depth_m is not None:
            msg.depth = depth_m
        if 'svs' in enabled and toks.get('svs') is not None:
            msg.svs = float(toks['svs'])
        if 'speed' in enabled and toks.get('speed') is not None:
            msg.speed = float(toks['speed'])
        if 'bt' in enabled and toks.get('bt') is not None:
            msg.bt = sanitize(toks['bt'])[:max_bt_len]
        if not (msg.HasField('lat') or msg.HasField('lon')
                or msg.HasField('depth') or msg.HasField('svs')
                or msg.HasField('speed') or msg.HasField('bt')):
            return b''
        return pack(msg)

    payload = build(tokens)
    if max_payload_len and len(payload) > max_payload_len:
        for field in _TRIM_ORDER:
            if len(payload) <= max_payload_len:
                break
            if tokens.get(field) is not None:
                tokens[field] = None
                payload = build(tokens)
    return payload


def encode_telemetry(
    enabled_fields: Iterable[str],
    position: tuple[float, float] | None = None,
    depth: float | None = None,
    svs: float | None = None,
    speed: float | None = None,
    bt: str | None = None,
    max_bt_len: int = 32,
    max_payload_len: int = 0,
) -> bytes:
    """Encode enabled telemetry fields as DCCL bytes plus a CRC-8 trailer (precision is in the proto)."""
    return _encode_dccl(
        enabled_fields, position, depth, svs, speed, bt,
        max_bt_len, max_payload_len)


def _decode_dccl(payload: bytes | bytearray | str) -> dict[str, object] | None:
    from serial_ping_pkg.common.dccl_codec import _ensure_dccl, unpack
    _ensure_dccl()
    from serial_ping_pkg.common import dccl_acoustic_pb2 as acoustic_pb2

    raw = (payload if isinstance(payload, (bytes, bytearray))
           else payload.encode('latin-1'))
    try:
        msg = unpack(raw)
    except Exception:
        return None
    if not isinstance(msg, acoustic_pb2.BeaconTelemetry):
        return None
    out: dict[str, object] = {}
    if msg.HasField('lat') and msg.HasField('lon'):
        out['position'] = (msg.lat, msg.lon)
    if msg.HasField('depth'):
        out['depth'] = msg.depth
    if msg.HasField('svs'):
        out['svs'] = msg.svs
    if msg.HasField('speed'):
        out['speed'] = msg.speed
    if msg.HasField('bt'):
        out['bt'] = msg.bt
    return out


def decode_telemetry(payload: bytes | bytearray | str | None) -> dict[str, object] | None:
    """Decode a DCCL telemetry payload to a dict.

    Returns ``None`` if decode fails. Returns ``{}`` for empty input.
    """
    if payload is None or payload == b'' or payload == '':
        return {}
    return _decode_dccl(payload)
