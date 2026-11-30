"""Distances and offsets on the WGS84 ellipsoid, in degrees and metres.

Every lat/lon <-> metre conversion in the package goes through GeographicLib's
WGS84 geodesics (the same library smarc2's georef uses), so two nodes never
disagree about the same geometry.

Latitude and longitude are decimal degrees (WGS84). East and north are metres
from the reference point: ``hypot(east, north)`` is the geodesic distance and
``atan2(east, north)`` the azimuth at the reference, clockwise from north.
"""

import math

from geographiclib.geodesic import Geodesic


def geodesic_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Geodesic distance (m) between two lat/lon points on WGS84."""
    return Geodesic.WGS84.Inverse(lat1, lon1, lat2, lon2)['s12']


def offset_latlon(lat: float, lon: float, east_m: float, north_m: float) -> tuple[float, float]:
    """(lat, lon) reached by going ``east_m`` east and ``north_m`` north of (lat, lon).

    The offset is a distance and an azimuth at (lat, lon), walked along the
    geodesic, so ``geodesic_m`` back to the start is exactly ``hypot(east_m, north_m)``.
    """
    # atan2(east, north): azimuth clockwise from north, the geodesic convention.
    azimuth_deg = math.degrees(math.atan2(east_m, north_m))
    end = Geodesic.WGS84.Direct(lat, lon, azimuth_deg, math.hypot(east_m, north_m))
    return end['lat2'], end['lon2']


def enu_from_latlon(lat0: float, lon0: float, lat: float, lon: float) -> tuple[float, float]:
    """(east_m, north_m) of (lat, lon) from (lat0, lon0); inverse of ``offset_latlon``."""
    line = Geodesic.WGS84.Inverse(lat0, lon0, lat, lon)
    azimuth_rad = math.radians(line['azi1'])
    return line['s12'] * math.sin(azimuth_rad), line['s12'] * math.cos(azimuth_rad)


def clamp_speed(v_east_mps: float, v_north_mps: float, max_speed_mps: float) -> tuple[float, float]:
    """(v_east_mps, v_north_mps) scaled down to ``max_speed_mps`` if faster; the heading is kept.

    ``max_speed_mps`` must be >= 0: a negative limit would flip the heading.
    """
    if max_speed_mps < 0.0:
        raise ValueError(f'clamp_speed: max_speed_mps={max_speed_mps} must be >= 0')
    speed_mps = math.hypot(v_east_mps, v_north_mps)
    if speed_mps <= max_speed_mps:
        return v_east_mps, v_north_mps
    scale = max_speed_mps / speed_mps
    return v_east_mps * scale, v_north_mps * scale


def altitude_from_depth(depth: object) -> float:
    """Altitude (m) for a published GeoPoint/NavSatFix from a depth (m, +down).

    Altitude here is up from the sea surface, not the WGS84 ellipsoid: a
    vehicle at depth d is at -d. A missing or non-numeric depth is unknown and
    gives 0, not NaN, because the WARA-PS bridge turns these messages into
    JSON. A negative depth (sensor noise at the surface) counts as 0. The
    depth is ``object`` because one caller reads it straight from telemetry
    JSON (the inference node's reported fix), where it can be anything.
    """
    if isinstance(depth, bool):
        # A JSON true/false is not a depth, though float() would take it.
        return 0.0
    try:
        depth_m = float(depth)
    except (TypeError, ValueError):
        return 0.0
    # NaN and infinity are not JSON either; a zero depth gives 0.0, not -0.0
    # (JSON would carry the sign).
    return 0.0 if not math.isfinite(depth_m) or depth_m <= 0.0 else -depth_m
