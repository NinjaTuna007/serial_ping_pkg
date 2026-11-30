"""Helpers for the serial protocol spoken with the Teensy 4.1 OWTT front-end.

The Teensy sits between the host (this ROS stack) and the Succorfish modem.
The host configures the Teensy's behaviour with a ``$Y`` command and then either
feeds it GPS positions (transmitter) or consumes time-delta reports (receiver).
In "wire" mode the Teensy is transparent and the host talks to the modem
directly.

Wire format (per the Teensy firmware, OWTT_Modem_LoLo_ver1):

    Config:   ``$Y<own_id(3)><mode><args>``
              ``$Y007W``         set address 007, WIRE mode
              ``$Y101R``         set address 101, RECEIVER mode
              ``$Y042T0001s``    address 042, TRANSMITTER, listen 000 (first), every 1 epoch
              ``$Y042T0074s``    address 042, TRANSMITTER, wait for 007, every 4 epochs
    GPS:      ``$G<lat>,<lon>``  (transmitter mode only; ASCII store, not forwarded)
    Telemetry: ``$K<nn><payload>`` (opaque host bytes; Teensy stores as-is)
    Broadcast (Teensy -> modem, automatic): ``$Bnn…`` (envelope + application)
    Modem broadcast relayed to host: ``#B<id(3)><nn(2)><data>``
    OWTT delta (after a timed modem line): ``#I<delta_us>``

Stick GPS on air is host-packed DCCL ``Pose`` (id 125) sent as ``$K``. The
Teensy shunts those bytes and does timing. ``$G`` remains a valid ASCII store
command but the OWTT leader does not use it.
"""

from dataclasses import dataclass
from enum import Enum

from serial_ping_pkg.tuper_owtt.teensy_envelope import application_as_text, as_bytes, unwrap_timestamp_envelope


class TeensyMode(str, Enum):
    """What the Teensy does with the modem; the value is the launch/parameter word."""

    RECEIVER = "receiver"
    TRANSMITTER = "transmitter"
    WIRE = "wire"


# Single-letter codes used inside the $Y config command.
_MODE_CODE = {
    TeensyMode.RECEIVER: "R",
    TeensyMode.TRANSMITTER: "T",
    TeensyMode.WIRE: "W",
}


def normalize_modem_id(value: int | float | str | None, width: int = 3, default: str = "000") -> str:
    """Coerce a modem id into a canonical zero-padded string (e.g. ``'069'``).

    ``ros2 launch`` will happily turn a numeric-looking override such as ``069``
    into the float ``69.0`` (even when the ``<param>`` declares ``type="str"``),
    and a config YAML may store it as an int. This accepts ``str`` / ``int`` /
    ``float`` and returns the canonical ``width``-digit id, restoring any leading
    zero that the numeric coercion dropped. Non-numeric values pass through
    unchanged.
    """
    if value is None or isinstance(value, bool):
        value = default
    if isinstance(value, float):
        value = int(round(value))
    s = str(value).strip()
    if s.endswith(".0") and s[:-2].isdigit():  # stringified float, e.g. '69.0'
        s = s[:-2]
    return s.zfill(width) if s.isdigit() else s


def build_config_command(mode: TeensyMode | str, own_modem_id: int | str, listen_for_modem_id: int | str = "000",
                         broadcast_interval_s: int = 4, prefix: str = "$Y") -> str:
    """Build the ``$Y<own_id><mode><args>`` config command sent to the Teensy.

    ``own_modem_id`` is THIS node's modem address (set on the modem by the
    Teensy). Examples:
        receiver     -> ``$Y101R``
        transmitter  -> ``$Y042T0001s``   (listen 000 == go first, every 1 epoch)
        transmitter  -> ``$Y042T0074s``   (wait to hear modem 007, every 4 epochs)
        wire         -> ``$Y007W``
    """
    mode = TeensyMode(mode)
    code = _MODE_CODE[mode]
    own = normalize_modem_id(own_modem_id)
    if mode == TeensyMode.TRANSMITTER:
        listen = normalize_modem_id(listen_for_modem_id)
        return f"{prefix}{own}{code}{listen}{broadcast_interval_s}s"
    # Receiver is forcibly a non-broadcasting follower; wire is a pure passthrough.
    return f"{prefix}{own}{code}"


def build_gps_command(lat: float, lon: float, prefix: str = "$G") -> str:
    """Build the ``$G<lat>,<lon>`` command that updates the transmitter's GPS.

    Lat/lon are formatted with ``ascii_on_air.LATLON_DECIMALS``. The Teensy stores the
    substring after ``$G`` and puts it on air unchanged.
    """
    from serial_ping_pkg.common.ascii_on_air import format_latlon
    return f'{prefix}{format_latlon(lat, lon)}'


def build_telemetry_command(payload: bytes | str, prefix: str = "$K") -> bytes | str:
    """Build ``$K<nn><payload>`` for the transmitter.

    ``$K`` is used (not ``$T``) because ``$T`` is a Succorfish modem command.
    ``nn`` is the two-digit byte length of ``payload`` (same rule as ``$B``),
    so a DCCL blob may contain CR/LF/NUL. The Teensy stores the bytes as-is
    and broadcasts them on the PPS schedule (envelope + application).

    ``payload`` is the application (DCCL bytes, or an ASCII control word).
    ``bytes`` return ``bytes`` (caller uses
    ``write_bytes``); an all-ASCII ``str`` still returns ``str`` for the old
    newline path, but prefer ``bytes``.
    """
    from succorfish_driver.nm3_frame import length_prefixed
    raw = as_bytes(payload)
    cmd = length_prefixed(prefix, raw)
    if isinstance(payload, str) and application_as_text(raw) is not None:
        return cmd.decode('ascii')
    return cmd


def build_broadcast_command(data: bytes | str, prefix: str = "$B") -> bytes | str:
    """Build a one-shot Succorfish broadcast command ``$B<nn><data>``.

    ``nn`` is the 2-digit byte length of ``data``. In transmitter mode the
    Teensy passes such a command straight to the modem (it is not a ``$Y``/``$G``
    /``$K`` command), so it is broadcast immediately rather than on the PPS
    schedule -- handy for short control acknowledgements (e.g. ``OK``).

    ``data`` may be ``str`` or ``bytes``. Returns ``bytes`` when ``data`` is
    binary so the caller can ``write_bytes``; ASCII still returns ``str``.
    """
    from succorfish_driver.nm3_frame import length_prefixed
    raw = as_bytes(data)
    cmd = length_prefixed(prefix, raw)
    if isinstance(data, str) and application_as_text(raw) is not None:
        return cmd.decode('ascii')
    return cmd


def parse_broadcast_payload(line: bytes | str, prefix: str = "#B") -> tuple[str, bytes | str] | None:
    """Parse a Succorfish broadcast frame into ``(modem_id, application_data)``.

    Format: ``#B<modem_id(3)><num_chars(2)><data>``. ``data`` may be a stick-v1
    timestamp envelope; this returns the *application* payload after unwrapping
    (DCCL, an ASCII control word, or any other blob).

    ``line`` may be ``str`` or ``bytes``. Application is ``str`` when ASCII,
    ``bytes`` when not. Returns ``None`` if the frame is not a parseable broadcast.
    """
    from succorfish_driver.nm3_frame import parse
    msg = parse(line)
    if msg is None:
        return None
    want = 'unicast' if prefix in ('#U', b'#U') else 'broadcast'
    if msg.kind != want:
        return None
    application = unwrap_timestamp_envelope(msg.payload)
    if msg.kind == 'broadcast':
        return msg.source_id, application
    return '000', application


def parse_owtt_delta(line: bytes | bytearray | str, prefix: str = "#I") -> float | None:
    """Return the raw OWTT delta (microseconds) from a Teensy report line.

    Returns ``None`` if the line is not an OWTT-delta line.

    Stick-v1 emits ``#I`` as the absolute TX→RX one-way travel time (can
    exceed 1 s for long ranges). The local PPS residual, when needed, is the
    ``#J`` second field or the ``#OWTT`` ``delta_us`` column.
    """
    if isinstance(line, (bytes, bytearray)):
        try:
            line = bytes(line).decode('ascii')
        except UnicodeDecodeError:
            return None
    if not line.startswith(prefix):
        return None
    try:
        return float(line[len(prefix):].strip())
    except ValueError:
        return None


def delta_to_range_m(delta_us: float, offset_us: float, sound_velocity_mps: float) -> float:
    """Convert a one-way travel-time delta into a range in metres.

    range = (delta_t - offset) * 1e-6 * c
    """
    return (float(delta_us) - float(offset_us)) * 1e-6 * float(sound_velocity_mps)


@dataclass(frozen=True)
class BroadcastPosition:
    """A leader's position from its DCCL ``Pose``."""

    lat: float
    lon: float
    depth: float | None   # m, +down; None when the leader sent none (a surface vehicle, or one without a depth sensor)


def _pose_from_application(data: str | bytes) -> BroadcastPosition:
    """Decode a DCCL ``Pose`` from application bytes. Raises ``ValueError`` saying why it is not one."""
    raw = as_bytes(data)
    if len(raw) < 2:
        raise ValueError('short application')
    try:
        from serial_ping_pkg.common.dccl_codec import unpack
        msg = unpack(raw)
    except Exception as exc:
        raise ValueError(f'{type(exc).__name__}: {exc}') from exc
    # libdccl may return a dynamically loaded class, not dccl_acoustic_pb2.Pose.
    name = getattr(getattr(msg, 'DESCRIPTOR', None), 'name', None)
    if name != 'Pose':
        raise ValueError(f'not Pose ({name!r})')
    depth = float(msg.depth) if msg.HasField('depth') else None
    return BroadcastPosition(lat=float(msg.lat), lon=float(msg.lon), depth=depth)


def parse_broadcast_position(line: bytes | str, prefix: str = "#B") -> BroadcastPosition | None:
    """Leader position from a relayed ``#B``: DCCL ``Pose`` only.

    Stick GPS on air is packed ``Pose`` after the envelope. Returns the
    position, or ``None`` when ``line`` is not a broadcast (the sender's modem
    id is ``parse_broadcast_payload``'s).
    A broadcast that carries something else (ASCII ``lat,lon``, a
    ``BeaconTelemetry`` the surface unit owns, garbage) raises ``ValueError``
    saying why.
    """
    parsed = parse_broadcast_payload(line, prefix=prefix)
    if parsed is None:
        return None
    _modem_id, data = parsed
    return _pose_from_application(data)
