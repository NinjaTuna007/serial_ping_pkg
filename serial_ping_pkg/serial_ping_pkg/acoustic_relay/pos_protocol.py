"""Pure wire-format helpers for the acoustic-relay position broadcast.

The relay broadcasts a SMaRC vehicle's GPS (plus optional depth/heading) over
the acoustic modem and the receiver decodes it on the far side. Both the
outbound ``$B`` builder and the inbound ``#B`` parser live here, free of ROS and
serial I/O, so they can be unit-tested directly (mirrors
``tuper_owtt.teensy_interface``).

Frame layout (``<num_chars>`` is the byte count of the payload that follows,
including the field-separating commas)::

    outbound: $B<num_chars><lat>,<lon>[,<depth>[,<heading>]]
    inbound:  #B<modem_id(3)><num_chars(2)><lat>,<lon>[,<depth>[,<heading>]]

``lat``/``lon`` use ``ascii_on_air.LATLON_DECIMALS`` (7), ``depth`` is zero-padded
``DDD.DD`` (clamped to [0, 999.99]) and ``heading`` is ``DDD`` (clamped to
[0, 359]). See ``serial_ping_pkg.common.ascii_on_air``.
"""

from serial_ping_pkg.common.ascii_on_air import (
    format_depth_padded,
    format_heading,
    format_latlon,
)
from succorfish_driver.nm3_frame import Nm3FrameKind, build_broadcast, parse


def build_pos_broadcast(lat: float, lon: float, depth: float | None, heading: float | None) -> str:
    """Build the outbound ``$B`` position broadcast frame (no trailing CRLF).

    Depth and heading are clamped and width-padded via ``ascii_on_air``. A
    field that is None is left out, so the receiver never reads a made-up 0.
    The fields are positional, so a heading only goes out after a depth.
    The caller appends CRLF before writing to the modem.
    """
    fields = [format_latlon(lat, lon)]
    if depth is not None:
        fields.append(format_depth_padded(depth))
        if heading is not None:
            fields.append(format_heading(heading))
    return build_broadcast(','.join(fields)).decode('ascii')


def parse_pos_broadcast(line: str | bytes) -> tuple[str, float, float, float | None, int | None] | None:
    """Parse an inbound ``#B`` position broadcast.

    Returns ``(modem_id, lat, lon, depth, heading)`` where ``modem_id`` is the
    3-char id string, ``lat``/``lon``/``depth`` are floats and ``heading`` is an
    int; ``depth`` and/or ``heading`` are ``None`` when the payload omits them
    (2 fields -> both None, 3 fields -> heading None). Returns ``None`` for a
    malformed frame (wrong prefix, too short, bad length field, length mismatch,
    fewer than two fields, or non-numeric lat/lon).
    """
    msg = parse(line)
    if msg is None or msg.kind is not Nm3FrameKind.BROADCAST or msg.source_id is None:
        return None
    text = msg.payload_text()
    if text is None:
        return None
    modem_id = msg.source_id
    parts = text.split(',')
    if len(parts) < 2:
        return None
    try:
        lat = float(parts[0])
        lon = float(parts[1])
    except ValueError:
        return None
    depth = None
    heading = None
    try:
        if len(parts) == 4:
            depth = float(parts[2])
            heading = int(parts[3])
        elif len(parts) == 3:
            depth = float(parts[2])
    except ValueError:
        return None
    return modem_id, lat, lon, depth, heading
