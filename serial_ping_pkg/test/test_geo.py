"""Pure tests for common/geo.py: the package's one earth model (WGS84 geodesics)."""

import pytest

from serial_ping_pkg.common.geo import altitude_from_depth, enu_from_latlon, geodesic_m, offset_latlon


def test_geodesic_known_wgs84_pair() -> None:
    """JFK (40.6, -73.8) to LHR (51.6, -0.5): 5551759.400319 m, GeographicLib's published example."""
    assert geodesic_m(40.6, -73.8, 51.6, -0.5) == pytest.approx(5551759.400319, abs=1e-6)


@pytest.mark.parametrize('east_m, north_m', [
    (0.0, 0.0),
    (123.4, -56.7),
    (-300.0, 400.0),
    (-2000.0, 1500.0),
])
def test_offset_then_enu_round_trip(east_m: float, north_m: float) -> None:
    """enu_from_latlon undoes offset_latlon, and the distance is hypot(east, north)."""
    lat0, lon0 = 58.25, 11.45
    lat, lon = offset_latlon(lat0, lon0, east_m, north_m)
    back_e, back_n = enu_from_latlon(lat0, lon0, lat, lon)
    assert back_e == pytest.approx(east_m, abs=1e-6)
    assert back_n == pytest.approx(north_m, abs=1e-6)
    assert geodesic_m(lat0, lon0, lat, lon) == pytest.approx((east_m ** 2 + north_m ** 2) ** 0.5, abs=1e-6)


def test_enu_then_offset_round_trip() -> None:
    """offset_latlon undoes enu_from_latlon."""
    lat0, lon0 = 58.8, 17.6
    lat, lon = 58.81, 17.61
    east_m, north_m = enu_from_latlon(lat0, lon0, lat, lon)
    back_lat, back_lon = offset_latlon(lat0, lon0, east_m, north_m)
    assert back_lat == pytest.approx(lat, abs=1e-9)
    assert back_lon == pytest.approx(lon, abs=1e-9)


@pytest.mark.parametrize('depth, altitude', [
    (12.5, -12.5),
    ('3.0', -3.0),
    (0.0, 0.0),
    (-0.4, 0.0),
    (None, 0.0),
    ('deep', 0.0),
    (float('nan'), 0.0),
    (float('inf'), 0.0),
    ('-inf', 0.0),
    (True, 0.0),
])
def test_altitude_is_minus_depth_and_zero_when_unknown(depth: object, altitude: float) -> None:
    """Up from the sea surface; a missing, junk or negative depth is 0, never -0.0 or NaN."""
    got = altitude_from_depth(depth)
    assert got == altitude and str(got) == str(altitude)
