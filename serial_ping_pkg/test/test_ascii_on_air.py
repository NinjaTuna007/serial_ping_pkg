"""Tests for the ASCII on-air decimal catalog.

Exercises ``serial_ping_pkg.common.ascii_on_air`` directly (no ROS, no hardware):
constants, formatters, clamping, and that the centimetre-scale position axes
share one grain. DCCL bounds are in ``proto/dccl_acoustic.proto``, not here.
"""

import pytest

from serial_ping_pkg.common.ascii_on_air import (
    DEPTH_DECIMALS,
    DEPTH_MAX,
    HEADING_DECIMALS,
    LATLON_DECIMALS,
    format_depth_padded,
    format_heading,
    format_latlon,
)


def test_catalog_values():
    """Locked on-air grain: ~1 cm position, integer heading."""
    assert LATLON_DECIMALS == 7
    assert DEPTH_DECIMALS == 2
    assert HEADING_DECIMALS == 0


def test_format_latlon_seven_places():
    """Lat/lon print at 7 decimal places (rounded)."""
    assert format_latlon(59.12345678, 18.87654321) == '59.1234568,18.8765432'


def test_format_latlon_precision_override():
    """Beacon may drop digits without editing the catalog."""
    assert format_latlon(59.1, 18.8, decimals=4) == '59.1000,18.8000'


def test_format_depth_padded():
    """Relay depth is DDD.DD."""
    assert format_depth_padded(42.5) == '042.50'
    assert format_depth_padded(0.0) == '000.00'


def test_format_depth_padded_clamps():
    """Relay depth clamps to [0, DEPTH_MAX]."""
    assert format_depth_padded(-5.0) == '000.00'
    assert format_depth_padded(1500.0) == f'{DEPTH_MAX:06.2f}'
    assert DEPTH_MAX == pytest.approx(999.99)


def test_format_heading_clamps_and_pads():
    """Heading is integer degrees in 000..359."""
    assert format_heading(270) == '270'
    assert format_heading(0) == '000'
    assert format_heading(-10) == '000'
    assert format_heading(400) == '359'
