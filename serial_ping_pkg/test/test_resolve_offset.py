"""The follower's ``_resolve_offset`` glue and the modem position helper, without a ROS graph.

The surface unit's side is pure now and tested in ``test_surface_unit.py``.

Each test calls the real unbound method with a stand-in ``self`` that carries
only the attributes the method reads and a logger that records lines.
"""

from types import SimpleNamespace

import pytest
from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import PointStamped
from smarc_georef_cpp import TransformException

from serial_ping_pkg.common.geo import offset_latlon
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator, OffsetSource
from serial_ping_pkg.tuper_owtt.modem_position import modem_latlon
from serial_ping_pkg.tuper_owtt.owtt_follower_node import OwttFollowerNode

C_MPS = 1500.0
CONFIGURED_US = 79500.0
TRUE_OFFSET_US = 78000.0
HERE = (59.0, 18.0)
# 500 m away (300 m E, 400 m N), so every sample sees a 500 m true range.
THERE = offset_latlon(*HERE, 300.0, 400.0)
DELTA_US = TRUE_OFFSET_US + 500.0 / C_MPS * 1e6
MODEM_FRAME = 'stick_3/modem_link'


class _RecordingLogger:
    """Stands in for rclpy's logger; keeps info and warn lines so tests can check what was said."""

    def __init__(self) -> None:
        """Start with no lines."""
        self.lines: list[str] = []
        self.warnings: list[str] = []

    def info(self, message: str, **_kwargs: object) -> None:
        """Record one info line; throttle arguments are ignored."""
        self.lines.append(message)

    def warn(self, message: str, **_kwargs: object) -> None:
        """Record one warning; throttle arguments are ignored."""
        self.warnings.append(message)


class _FakeGeoref:
    """Stands in for GeorefUtils: every frame is at HERE, or tf has nothing yet."""

    def __init__(self, has_frame: bool = True) -> None:
        """Answer with HERE when ``has_frame``, else raise as GeorefUtils does before tf arrives."""
        self.has_frame = has_frame
        self.frames_asked: list[str] = []

    def point_stamped_to_geopoint(self, point: PointStamped) -> GeoPoint:
        """Record the frame asked for and return HERE."""
        self.frames_asked.append(point.header.frame_id)
        if not self.has_frame:
            raise TransformException(f'"{point.header.frame_id}" does not exist')
        return GeoPoint(latitude=HERE[0], longitude=HERE[1])


def _follower(auto_calibrate: bool = True) -> SimpleNamespace:
    """Return a stand-in follower whose modem is at HERE and that locks after 2 samples."""
    logger = _RecordingLogger()
    return SimpleNamespace(
        auto_calibrate=auto_calibrate,
        sound_velocity=C_MPS,
        own_modem_id='001',
        robots={'069': {'name': 'lolo'}},
        georef=_FakeGeoref(),
        modem_frame=MODEM_FRAME,
        offset_calibrator=OffsetCalibrator(CONFIGURED_US, min_samples=2),
        get_logger=lambda: logger,
        logger=logger,
    )


def _resolve_follower(node: SimpleNamespace, leader_pos: tuple[float, float] | None) -> tuple[float, OffsetSource]:
    """Call OwttFollowerNode._resolve_offset for leader 069 at DELTA_US."""
    return OwttFollowerNode._resolve_offset(node, '069', DELTA_US, leader_pos)


def test_follower_provisional_then_locked() -> None:
    """Leader GPS known: provisional on sample 1, locked on 2, named by the leader's robot."""
    node = _follower()
    offset_us, source = _resolve_follower(node, THERE)
    assert offset_us == pytest.approx(TRUE_OFFSET_US, abs=1e-3)
    assert source is OffsetSource.AUTO_PROVISIONAL
    assert 'Calibrating offset for lolo/069: 1/2' in node.logger.lines[-1]
    assert _resolve_follower(node, THERE)[1] is OffsetSource.AUTO_LOCKED
    assert 'lolo/069' in node.logger.lines[-1] and 'Locked.' in node.logger.lines[-1]


def test_follower_without_leader_position_uses_configured_offset() -> None:
    """No leader fix yet: configured offset, nothing logged."""
    node = _follower()
    assert _resolve_follower(node, None) == (CONFIGURED_US, OffsetSource.CONFIG)
    assert node.logger.lines == []


def test_follower_asks_tf_only_while_calibrating() -> None:
    """A locked pair takes no more samples, so the follower stops asking tf for its modem."""
    node = _follower()
    for _ in range(4):
        _resolve_follower(node, THERE)
    assert node.georef.frames_asked == [MODEM_FRAME, MODEM_FRAME]


def test_follower_without_own_modem_in_tf_skips_the_sample() -> None:
    """No tf yet: the sample is skipped with a warning, not taken from the antenna."""
    node = _follower()
    node.georef.has_frame = False
    assert _resolve_follower(node, THERE) == (CONFIGURED_US, OffsetSource.CONFIG)
    assert 'skipping this auto-cal sample' in node.logger.warnings[-1]
    assert node.offset_calibrator.sample_count('069') == 0


def test_modem_latlon_reads_the_frame_origin() -> None:
    """The helper asks GeorefUtils for the frame's origin and returns (lat, lon)."""
    georef = _FakeGeoref()
    logger = _RecordingLogger()
    assert modem_latlon(georef, MODEM_FRAME, logger, 'not pushing $K') == HERE
    assert georef.frames_asked == [MODEM_FRAME]
    assert logger.warnings == []


def test_modem_latlon_warns_and_returns_none_before_tf() -> None:
    """Until tf has the frame: None, and a warning naming the frame and what was skipped."""
    logger = _RecordingLogger()
    assert modem_latlon(_FakeGeoref(has_frame=False), MODEM_FRAME, logger, 'not pushing $K') is None
    assert MODEM_FRAME in logger.warnings[-1] and 'not pushing $K' in logger.warnings[-1]
