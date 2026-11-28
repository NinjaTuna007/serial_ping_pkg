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
