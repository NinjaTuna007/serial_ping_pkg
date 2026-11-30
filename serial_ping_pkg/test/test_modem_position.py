"""The modem position helper (tuper_owtt/modem_position.py) with a fake GeorefUtils, no ROS graph.

The follower's and surface unit's offset logic is pure now and tested in
``test_owtt_follower.py`` and ``test_surface_unit.py``.
"""

from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import PointStamped
from smarc_georef_cpp import TransformException

from serial_ping_pkg.tuper_owtt.modem_position import modem_latlon

from recording_logger import RecordingLogger

HERE = (59.0, 18.0)
MODEM_FRAME = 'stick_3/modem_link'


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


def test_modem_latlon_reads_the_frame_origin() -> None:
    """The helper asks GeorefUtils for the frame's origin and returns (lat, lon)."""
    georef = _FakeGeoref()
    logger = RecordingLogger()
    assert modem_latlon(georef, MODEM_FRAME, logger, 'not pushing $K') == HERE
    assert georef.frames_asked == [MODEM_FRAME]
    assert logger.messages('warning') == []


def test_modem_latlon_warns_and_returns_none_before_tf() -> None:
    """Until tf has the frame: None, and a warning naming the frame and what was skipped."""
    logger = RecordingLogger()
    assert modem_latlon(_FakeGeoref(has_frame=False), MODEM_FRAME, logger, 'not pushing $K') is None
    assert MODEM_FRAME in logger.messages('warning')[-1] and 'not pushing $K' in logger.messages('warning')[-1]
