"""The stick-v1 TX timestamp envelope the Teensy puts in front of every broadcast's application.

``teensy_interface`` builds and parses the serial lines; this strips the
envelope from a heard broadcast so the nodes see only the application (a DCCL
``Pose`` or ``BeaconTelemetry``, or an ASCII word).
"""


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


def _as_bytes(data: bytes | bytearray | memoryview | str) -> bytes:
    """``data`` as bytes; a ``str`` is taken as latin-1, one byte per character."""
    if isinstance(data, (bytes, bytearray, memoryview)):
        return bytes(data)
    if isinstance(data, str):
        return data.encode('latin-1')
    raise TypeError(f'expected bytes or str, got {type(data)!r}')


def application_as_text(data: bytes | str) -> str | None:
    """Return ASCII text, or None when ``data`` is a binary application blob."""
    if isinstance(data, bytes):
        try:
            return data.decode('ascii')
        except UnicodeDecodeError:
            return None
    return data


def unwrap_timestamp_envelope(data: bytes | str) -> bytes | str:
    """Strip a stick-v1 TX timestamp envelope if present.

    Returns the application. When ``data`` is not enveloped (a control
    word, raw DCCL, …), it is returned unchanged.

    ``data`` may be ``str`` or ``bytes``. A binary application slot (DCCL)
    is returned as ``bytes``; ASCII application is returned as ``str``.

    The envelope fields (TX second, sequence, timing mode, holdover age) are
    checked for shape but not returned: nothing reads them on the host.
    """
    raw = _as_bytes(data)
    if not raw or raw[0] != ord('T'):
        if isinstance(data, str):
            return data
        text = application_as_text(raw)
        return text if text is not None else raw

    # T<ss>|<seq:hex>|<P|H|W>[|<holdover:hex>]|<application>
    i = 1
    while i < len(raw) and 48 <= raw[i] <= 57:
        i += 1
    if i == 1 or i >= len(raw) or raw[i] != ord('|'):
        app = application_as_text(raw)
        return app if app is not None else data
    try:
        tx_second = int(raw[1:i])
    except ValueError:
        app = application_as_text(raw)
        return app if app is not None else data
    if tx_second > 59:
        app = application_as_text(raw)
        return app if app is not None else data

    rest = raw[i + 1:]
    j = rest.find(b'|')
    if j < 0:
        app = application_as_text(raw)
        return app if app is not None else data
    try:
        sequence = int(rest[:j], 16)
    except ValueError:
        app = application_as_text(raw)
        return app if app is not None else data
    if sequence > 0xFFFF:
        app = application_as_text(raw)
        return app if app is not None else data

    rest = rest[j + 1:]
    if len(rest) < 2 or rest[0] not in (ord('P'), ord('H'), ord('W')) or rest[1] != ord('|'):
        app = application_as_text(raw)
        return app if app is not None else data
    timing_mode = chr(rest[0])
    rest = rest[2:]

    if timing_mode == 'H':
        k = rest.find(b'|')
        if k < 0:
            app = application_as_text(raw)
            return app if app is not None else data
        try:
            int(rest[:k], 16)   # holdover age, hex: checked, not used
        except ValueError:
            app = application_as_text(raw)
            return app if app is not None else data
        application = rest[k + 1:]
    else:
        application = rest

    if not application:
        app = application_as_text(raw)
        return app if app is not None else data

    text = application_as_text(application)
    return text if text is not None else application
