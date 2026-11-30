"""ASCII on-air decimal catalog (not DCCL).

Used by ``$G`` and relay ``$B``. OWTT positions and beacon telemetry
are DCCL.
ROS messages stay full precision (``GeoPoint`` float64, ``Float32``, …).

DCCL bit layout is ``serial_ping_pkg/proto/dccl_acoustic.proto`` (packed by
``dccl_codec.py``). Do not copy min/max from here into that proto.

At 59 N, ``LATLON_DECIMALS=7`` is ~1 cm in latitude (~0.6 cm in longitude),
matching ``DEPTH_DECIMALS=2`` (1 cm) so the three position axes share one grain.

Relay ``format_depth_padded`` is a fixed ``DDD.DD`` field (max 999.99 m). That
width is the relay ASCII frame, not the DCCL depth cap (3 km).
"""

LATLON_DECIMALS = 7   # degrees; ~1 cm at 59 N
DEPTH_DECIMALS = 2    # metres (1 cm)
HEADING_DECIMALS = 0  # integer degrees

# Relay depth field is three integer digits + '.' + DEPTH_DECIMALS.
DEPTH_INT_DIGITS = 3
DEPTH_MAX = 10 ** DEPTH_INT_DIGITS - 10 ** (-DEPTH_DECIMALS)  # 999.99
HEADING_MAX = 359


def format_latlon(lat: float, lon: float, decimals: int | None = None) -> str:
    """Format ``lat,lon`` at ``LATLON_DECIMALS`` (or ``decimals`` if given)."""
    d = LATLON_DECIMALS if decimals is None else int(decimals)
    return f'{float(lat):.{d}f},{float(lon):.{d}f}'


def format_depth_padded(depth: float) -> str:
    """Clamp depth to ``[0, DEPTH_MAX]`` and zero-pad to the relay field width.

    With the catalog defaults this is ``DDD.DD`` (6 characters).
    """
    val = max(0.0, min(float(depth), DEPTH_MAX))
    width = DEPTH_INT_DIGITS + 1 + DEPTH_DECIMALS
    return f'{val:0{width}.{DEPTH_DECIMALS}f}'


def format_heading(heading: float) -> str:
    """Clamp heading to ``[0, HEADING_MAX]`` and format as zero-padded integer degrees."""
    val = max(0, min(int(heading), HEADING_MAX))
    return f'{val:03d}'
