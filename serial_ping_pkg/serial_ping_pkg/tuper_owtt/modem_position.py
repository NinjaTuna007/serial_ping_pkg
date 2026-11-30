"""The acoustic modem's lat/lon from tf, for the OWTT leader and follower.

The modem position is the origin of ``<robot_name>/modem_link`` converted to
lat/lon by smarc_georef_cpp's ``GeorefUtils`` through the tree's
``utm_<zone>_<band>`` frame. That includes the lever arm from the GPS antenna
and the vehicle's orientation, as tf has them.
"""


from geometry_msgs.msg import PointStamped
from smarc_georef_cpp import GeorefUtils, TransformException

from serial_ping_pkg.common.node_logger import NodeLogger

# Seconds between repeats of the "no modem position yet" warning.
_WARN_PERIOD_S = 5.0


def modem_latlon(
    georef: GeorefUtils,
    frame: str,
    logger: NodeLogger,
    what_skipped: str,
) -> tuple[float, float] | None:
    """Return the (lat, lon) of ``frame``'s origin, or None until tf has it.

    ``what_skipped`` finishes the throttled warning, e.g. "not pushing $K".
    None is normal right after startup, until the utm frame and the modem link
    have arrived over tf. The caller skips its work rather than fall back to
    the GPS antenna fix, which would add the lever arm as an error.
    """
    modem_origin = PointStamped()
    # A zero stamp asks tf for the latest transform.
    modem_origin.header.frame_id = frame
    try:
        geopoint = georef.point_stamped_to_geopoint(modem_origin)
    except TransformException as e:
        logger.warning(
            f'No position for {frame} from tf yet ({e}); {what_skipped}.',
            throttle_duration_sec=_WARN_PERIOD_S)
        return None
    return geopoint.latitude, geopoint.longitude
