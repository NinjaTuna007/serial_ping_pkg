"""Beacon telemetry: which fields a broadcast carries, and their DCCL ``BeaconTelemetry`` (id 124) plus CRC-8-ATM.

Application bytes sit after the Teensy timestamp envelope. Beacon and surface
unit both use this encoding.
"""

from collections.abc import Iterable

from serial_ping_pkg.common.dccl_codec import _depth_in_field, pack, unpack
# After dccl_codec: it registers the dccl options this generated module imports.
from serial_ping_pkg.common import dccl_acoustic_pb2 as acoustic_pb2

# The longest application a $K may carry: the NM3 sends at most 64 bytes, and
# the Teensy puts up to 20 bytes of envelope in front (T<ss>|<seq>|H|<age>| in
# holdover). Every BeaconTelemetry DCCL packs is far shorter, so a packet over
# it is a schema change, not a field to drop.
_MAX_APPLICATION_BYTES = 64 - 20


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


def encode_telemetry(
    enabled_fields: Iterable[str],
    position: tuple[float, float] | None = None,
    depth: float | None = None,
    svs: float | None = None,
    speed: float | None = None,
) -> bytes:
    """Encode enabled telemetry fields as DCCL bytes plus a CRC-8 trailer (precision is in the proto).

    Empty when none of the enabled fields has a value yet. Raises ``ValueError``
    if the packet would not fit the modem with the Teensy's envelope.
    """
    enabled = set(enabled_fields)
    msg = acoustic_pb2.BeaconTelemetry()
    if 'position' in enabled and position is not None:
        msg.lat, msg.lon = float(position[0]), float(position[1])
    depth_m = _depth_in_field(depth) if 'depth' in enabled else None
    if depth_m is not None:
        msg.depth = depth_m
    if 'svs' in enabled and svs is not None:
        msg.svs = float(svs)
    if 'speed' in enabled and speed is not None:
        msg.speed = float(speed)
    if not msg.ListFields():
        return b''
    payload = pack(msg)
    if len(payload) > _MAX_APPLICATION_BYTES:
        raise ValueError(
            f'BeaconTelemetry is {len(payload)} bytes, over the {_MAX_APPLICATION_BYTES}-byte '
            f'application the modem carries with the Teensy envelope; fields {sorted(enabled)}')
    return payload


def _decode_dccl(payload: bytes) -> dict[str, object] | None:
    try:
        msg = unpack(payload)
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
    # Nothing sends bt; kept so an older beacon's frame decodes.
    if msg.HasField('bt'):
        out['bt'] = msg.bt
    return out


def decode_telemetry(payload: bytes) -> dict[str, object] | None:
    """Decode a DCCL telemetry payload to a dict.

    Returns ``None`` if decode fails. Returns ``{}`` for empty input.
    """
    if not payload:
        return {}
    return _decode_dccl(payload)
