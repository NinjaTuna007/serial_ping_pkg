"""What a surface unit makes of what its modem hears. No ROS.

The Teensy hands the unit two things in turn: a beacon broadcast (telemetry,
or the beacon's OK to a command) and then the ``#I`` delta that timed it.
``SurfaceUnit`` pairs them into a ``RangeReport`` (or says why not), keeps the
per-pair offset calibration and the stick's acoustic contacts, and runs the
MQTT command side: which requests to transmit to the beacon, and which ack
to relay when its OK is heard.

Times are seconds on the caller's clock. Messages go to ``logger``, any object
with ``debug``/``info``/``warn``/``error(msg, **kw)`` that accepts rclpy's
``throttle_duration_sec`` keyword (an rclpy logger fits).
"""

import math
from dataclasses import dataclass

from serial_ping_pkg.common.acoustic_command import CommandCode, CommandFrame, modem_int, parse_command
from serial_ping_pkg.common.geo import geodesic_m
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator, OffsetSource
from serial_ping_pkg.owtt_beacon import beacon_telemetry as bt_codec
from serial_ping_pkg.owtt_beacon.acoustic_sensor import RangeReport, SoundVelocitySource, make_contact
from serial_ping_pkg.owtt_beacon.agent_map import Agent
from serial_ping_pkg.owtt_beacon.command_channel import ACK_STATUS_OK, BeaconCommandAck, BeaconCommandRequest
from serial_ping_pkg.tuper_owtt import teensy_interface as ti

# What an MQTT request may make the commander transmit to the beacon. Each is
# addressed and acked; ABORT_ALL is a shout with neither, so it is not here.
_MQTT_CODES = (
    CommandCode.START_TELEMETRY,
    CommandCode.STOP_TELEMETRY,
    CommandCode.ABORT,
    CommandCode.ENOUGH,
    CommandCode.ENOUGH_TASK,
)
# Acked request ids kept for de-duplication, and what is kept when that fills.
# The inference node re-sends a request every ~1.5 s for at most ~10 s, so a
# duplicate only follows its ack by a few seconds: the last ids are all that
# matter. A field day sees tens of START/STOP requests, so 256 is never the
# limit in practice; trimming to the newest 128 still covers minutes.
_ACKED_IDS_MAX = 256
_ACKED_IDS_KEPT = 128
# Command sequence numbers wrap here (16-bit DCCL field).
_SEQ_MAX = 65535


@dataclass
class _RelayingCommand:
    """A command request this unit relays an ack for once it hears the beacon's OK."""

    command: str        # the MQTT word, echoed in the ack
    request_id: str


@dataclass
class _AwaitingDelta:
    """A decoded beacon broadcast waiting for the Teensy's #I delta that times it."""

    modem_id: str
    telemetry: dict     # decoded beacon telemetry, keys as the beacon sent them


def _jsonable_telemetry(telemetry: dict) -> dict:
    """Decoded telemetry with the position tuple as ``{'lat', 'lon'}``, ready for JSON."""
    out = dict(telemetry)
    if 'position' in out and out['position'] is not None:
        lat, lon = out['position']
        out['position'] = {'lat': lat, 'lon': lon}
    return out


class SurfaceUnit:
    """One surface unit's ranging and command relay, fed by the node's serial and MQTT callbacks."""

    def __init__(
        self,
        *,
        unit_name: str,
        beacon_name: str,
        beacon_modem_id: str,
        own_modem_id: str,
        agents_by_modem: dict[str, Agent],
        telemetry_codec: str,
        min_range_m: float,
        max_range_m: float,
        auto_calibrate: bool,
        offset_calibrator: OffsetCalibrator,
        sound_velocity: float,
        is_commander: bool,
        logger: object,
    ) -> None:
        """Configure from the node's parameters; ``beacon_modem_id`` '' accepts any modem."""
        self.unit_name = unit_name
        self.beacon_name = beacon_name
        self.beacon_modem_id = beacon_modem_id
        self.own_modem_id = own_modem_id
        self.agents_by_modem = agents_by_modem
        self.telemetry_codec = telemetry_codec
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m
        self.auto_calibrate = auto_calibrate
        self.offset_calibrator = offset_calibrator
        self.is_commander = is_commander
        self.logger = logger
        # Set by the node's subscriptions.
        self.unit_position: tuple[float, float] | None = None
        self.sound_velocity = sound_velocity
        # Latest contact per beacon label, for the acoustic sensor document.
        self.contacts: dict[str, dict] = {}
        self._pending: _AwaitingDelta | None = None
        self._relaying: _RelayingCommand | None = None
        self._acked_request_ids: set[str] = set()
        self._cmd_seq = 0

    # ---------------------------------------------------------------- ranging

    def accepts_modem(self, modem_id: str) -> bool:
        """True for a modem in the agent map, or with no map, the configured beacon (any if unset)."""
        if self.agents_by_modem:
            return ti.normalize_modem_id(modem_id) in self.agents_by_modem
        if not self.beacon_modem_id:
            return True
        return modem_id == self.beacon_modem_id

    def beacon_label(self, modem_id: str) -> str:
        """The agent name for ``modem_id``, else the configured beacon name."""
        agent = self.agents_by_modem.get(ti.normalize_modem_id(modem_id))
        return agent.name if agent is not None else self.beacon_name

    def on_telemetry(self, modem_id: str, payload: bytes | str) -> dict | None:
        """Decode a telemetry broadcast and wait for its delta.

        Returns the telemetry ready for JSON (position as ``{'lat', 'lon'}``),
        or None when the frame is dropped.
        """
        if not self.accepts_modem(modem_id):
            self.logger.debug(f"Telemetry from modem {modem_id} is not in the agent map; ignoring.")
            self._pending = None
            return None
        telemetry = bt_codec.decode_telemetry(payload, codec=self.telemetry_codec)
        if telemetry is None:
            self.logger.warn(
                "Dropping telemetry frame (CRC-8 / DCCL decode failed).", throttle_duration_sec=5.0)
            self._pending = None
            return None
        self._pending = _AwaitingDelta(modem_id, telemetry)
        return _jsonable_telemetry(telemetry)

    def on_delta(self, delta_us: float, now: float) -> RangeReport | None:
        """Pair a ``#I`` delta with the telemetry before it: the report, or None (the reason is logged).

        Either way the telemetry is used up. A report also becomes the
        beacon's entry in ``contacts``.
        """
        if self._pending is None:
            self.logger.warn(
                "Got OWTT delta with no preceding telemetry frame, ignoring.", throttle_duration_sec=5.0)
            return None
        pending, self._pending = self._pending, None
        # Prefer the beacon's broadcast in-situ sound velocity over our own
        # sound velocity topic / frozen default.
        c, c_src = self.sound_velocity, SoundVelocitySource.LOCAL
        telem_svs = pending.telemetry.get('svs')
        if telem_svs is not None:
            try:
                c, c_src = float(telem_svs), SoundVelocitySource.BEACON
            except (TypeError, ValueError):
                pass

        # The offset for this modem pair: auto-calibrated while the beacon
        # seeds its GPS, else the configured one.
        offset_us, offset_src = self._resolve_offset(pending.modem_id, delta_us, c, pending.telemetry)
        rng = ti.delta_to_range_m(delta_us, offset_us, c)

        # Sanity guard: an OWTT range can't be negative, and is usually bounded.
        if rng < self.min_range_m or (self.max_range_m > 0.0 and rng > self.max_range_m):
            if rng < 0.0:
                why = (f"delta_us ({delta_us}) < offset_us ({offset_us:.0f}): "
                       "offset is too large for this link (mis-calibrated) "
                       "or the modems' clocks aren't PPS-synchronised")
            elif rng < self.min_range_m:
                why = f"below owtt.min_range_m ({self.min_range_m:.1f} m)"
            else:
                why = f"above owtt.max_range_m ({self.max_range_m:.1f} m)"
            self.logger.warn(
                f"Dropping unphysical range {rng:.1f} m ({why}); "
                f"delta={delta_us} us, offset={offset_us:.0f} us ({offset_src.value}), c={c:.1f} m/s.",
                throttle_duration_sec=5.0)
            return None

        label = self.beacon_label(pending.modem_id)
        report = RangeReport(
            surface_unit=self.unit_name,
            beacon=label,
            beacon_modem_id=pending.modem_id,
            stamp=now,
            unit_lat=self.unit_position[0] if self.unit_position else None,
            unit_lon=self.unit_position[1] if self.unit_position else None,
            range_m=float(rng),
            delta_us=float(delta_us),
            offset_us=float(offset_us),
            offset_src=offset_src,
            sound_velocity=float(c),
            sound_velocity_src=c_src,
            telemetry=_jsonable_telemetry(pending.telemetry),
        )
        self.contacts[label] = make_contact(report)
        return report

    def _resolve_offset(
        self,
        modem_id: str,
        delta_us: float,
        c: float,
        telemetry: dict,
    ) -> tuple[float, OffsetSource]:
        """Feed this delta to the calibrator if the beacon seeded its GPS, then return its offset.

        The true range is the slant from our antenna to the beacon's seeded
        position at its reported depth (0 if it sent none).
        """
        beacon_pos = telemetry.get('position')
        if (self.auto_calibrate and beacon_pos is not None
                and self.unit_position is not None and c > 0.0):
            depth = telemetry.get('depth') or 0.0
            slant = math.hypot(geodesic_m(*self.unit_position, *beacon_pos), depth)
            cal = self.offset_calibrator
            locked_now = cal.add_sample(modem_id, delta_us, slant, c)
            offset_us, _ = cal.offset_for(modem_id)
            count = cal.sample_count(modem_id)
            if locked_now:
                self.logger.info(
                    f"Auto-calibrated offset for pair (self {self.own_modem_id} "
                    f"<-> beacon {modem_id}): {offset_us:.0f} us from "
                    f"{count} seeded samples "
                    f"(configured was {cal.configured_offset_us:.0f} us). Locked.")
            elif count < cal.min_samples:
                self.logger.info(
                    f"Calibrating offset for beacon {modem_id}: "
                    f"{count}/{cal.min_samples} samples, "
                    f"provisional {offset_us:.0f} us "
                    f"(true range {slant:.1f} m).", throttle_duration_sec=2.0)
        return self.offset_calibrator.offset_for(modem_id)

    # -------------------------------------------------------- command channel

    def on_command_request(self, request: BeaconCommandRequest) -> CommandFrame | None:
        """Take an MQTT request; the frame to transmit to the beacon, if this unit is the commander.

        Every unit remembers the request so whoever hears the beacon's OK
        relays the ack. The requester repeats until acked, so a request
        already acked is ignored.
        """
        code = parse_command(request.command)
        if code not in _MQTT_CODES:
            return None
        if request.request_id in self._acked_request_ids:
            return None
        self._relaying = _RelayingCommand(request.command, request.request_id)
        if not self.is_commander:
            return None
        dest = modem_int(self.beacon_modem_id)
        own = modem_int(self.own_modem_id)
        if dest is None or own is None:
            self.logger.error(
                f"Not transmitting {request.command}: beacon.modem_id and own modem id "
                "must both be 001-255.")
            return None
        self._cmd_seq = 1 if self._cmd_seq >= _SEQ_MAX else self._cmd_seq + 1
        return CommandFrame(code, dest=dest, sender=own, seq=self._cmd_seq)

    def on_beacon_ok(self, modem_id: str, now: float) -> BeaconCommandAck | None:
        """The beacon's OK was heard: the ack to relay for the request waiting on it, if any."""
        if self._relaying is None:
            self.logger.debug("Heard OK with no pending command; ignoring.")
            return None
        relaying, self._relaying = self._relaying, None
        self._acked_request_ids.add(relaying.request_id)
        if len(self._acked_request_ids) > _ACKED_IDS_MAX:
            self._acked_request_ids = set(list(self._acked_request_ids)[-_ACKED_IDS_KEPT:])
        return BeaconCommandAck(
            command=relaying.command,
            status=ACK_STATUS_OK,
            unit=self.unit_name,
            beacon=self.beacon_name,
            beacon_modem_id=modem_id,
            request_id=relaying.request_id,
            stamp=now,
        )
