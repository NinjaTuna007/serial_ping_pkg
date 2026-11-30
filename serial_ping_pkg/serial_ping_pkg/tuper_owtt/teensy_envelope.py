"""The stick-v1 TX timestamp envelope the Teensy puts in front of every broadcast's application.

``teensy_interface`` builds and parses the serial lines; this strips the
envelope from a heard broadcast so the nodes see only the application (a DCCL
``Pose`` or ``BeaconTelemetry``, or an ASCII word).
"""

import re

# stick-v1 / LOLO_ver3 on-air envelope (before the application payload):
#   T<ss>|<seq:hex>|<P|H|W>[|<holdover_age_s:hex>]|<application>
# ss is the TX UTC time-of-minute (seconds, 0-59); broadcasts are PPS-aligned
# so the sub-second fraction is always ~0 and is omitted. Full unix seconds are
# redundant because propagation is only a few seconds; the Teensy resolves the
# minute against its own UTC. holdover is emitted only when non-zero (TX
# free-running); locked transmitters omit the field. Application (DCCL ``Pose``
# or ``BeaconTelemetry``, or an ASCII control word) follows. ROS ranging uses
# Teensy ``#I`` (absolute OWTT), so
# nodes unwrap this and ignore the TX stamp unless a caller asks.
# The holdover field is there exactly when the mode is H.
_ENVELOPE_RE = re.compile(rb'T(?P<second>[0-9]+)\|(?P<seq>[0-9A-Fa-f]+)\|(?:[PW]|H\|[0-9A-Fa-f]+)\|')


def unwrap_timestamp_envelope(data: bytes) -> bytes:
    """The application after a stick-v1 TX timestamp envelope, or ``data`` unchanged when it is not one.

    A control word, raw DCCL or a malformed envelope comes back as it was.
    The envelope fields (TX second, sequence, timing mode, holdover age) are
    checked for shape but not returned: nothing reads them on the host.
    """
    application = _application_after_envelope(data)
    return data if application is None else application


def _application_after_envelope(raw: bytes) -> bytes | None:
    """``raw``'s application when it is a well-formed envelope, else None."""
    # T<ss>|<seq:hex>|<P|H|W>[|<holdover:hex>]|<application>
    head = _ENVELOPE_RE.match(raw)
    if head is None or int(head['second']) > 59 or int(head['seq'], 16) > 0xFFFF:
        return None
    return raw[head.end():] or None
