"""One writer for an underwater agent's sensors.

Every stick publishes the broadcast it heard. This keeps the first copy of
each broadcast and writes that agent's position, depth, and speed. A second
copy inside the cluster window is the same ping. A different payload in that
window is logged and skipped. The next broadcast, a few seconds later, is a
new write.

While the vehicle's own heartbeat is fresh, the vehicle owns those topics.
"""

import json
from dataclasses import dataclass

from serial_ping_pkg.common.geo import altitude_from_depth
from serial_ping_pkg.owtt_beacon.acoustic_sensor import vehicle_namespace
from serial_ping_pkg.owtt_beacon.agent_map import Agent

# A vehicle's own heartbeat older than this (s) means its sensors are not
# reaching WARA-PS, so the acoustic copy takes over.
DEFAULT_STALE_S = 10.0
# Copies of one broadcast from different sticks arrive within this (s) of each
# other over MQTT; the beacon's next broadcast is seconds later.
DEFAULT_CLUSTER_WINDOW_S = 1.5


def _float_or_none(value: object) -> float | None:
    if isinstance(value, bool) or value is None:
        return None
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def sensor_payloads(telemetry: dict | None) -> list[tuple[str, str]]:
    """MQTT bodies for the standard WARA-PS sensors this payload can fill."""
    telemetry = telemetry or {}
    out: list[tuple[str, str]] = []
    position = telemetry.get('position')
    lat = lon = None
    if isinstance(position, dict):
        lat = _float_or_none(position.get('lat'))
        lon = _float_or_none(position.get('lon'))
    elif isinstance(position, (list, tuple)) and len(position) >= 2:
        lat = _float_or_none(position[0])
        lon = _float_or_none(position[1])
    depth = _float_or_none(telemetry.get('depth'))
    if lat is not None and lon is not None:
        out.append(('sensor/position', json.dumps({
            'latitude': lat,
            'longitude': lon,
            'altitude': altitude_from_depth(depth),
            'type': 'GeoPoint',
        })))
    if depth is not None:
        out.append(('sensor/depth', json.dumps(depth)))
    speed = _float_or_none(telemetry.get('speed'))
    if speed is not None:
        out.append(('sensor/speed', json.dumps(speed)))
    return out


@dataclass
class _OpenBroadcast:
    """The broadcast last written for a vehicle: copies inside the window are the same ping."""

    time: float      # s, when it was written, on the caller's clock
    cluster: str     # cluster_id of its payload


class ContactRelay:
    """Stick contacts in, the agent's WARA-PS sensor publishes out; first copy of a broadcast wins."""

    def __init__(
        self,
        agents_by_name: dict[str, Agent],
        stale_s: float = DEFAULT_STALE_S,
        cluster_window_s: float = DEFAULT_CLUSTER_WINDOW_S,
    ) -> None:
        """Hand over to the vehicle while its heartbeat is under ``stale_s`` old."""
        self.agents_by_name = agents_by_name
        self.stale_s = float(stale_s)
        self.cluster_window_s = float(cluster_window_s)
        self._heartbeat: dict[str, float] = {}   # vehicle namespace -> arrival time
        self._open: dict[str, _OpenBroadcast] = {}   # by vehicle namespace

    def note_heartbeat(self, topic: str, payload: str, now: float) -> bool:
        """Record that the vehicle under ``topic`` is alive at ``now``.

        Returns whether ``topic`` is a heartbeat topic at all, so the caller
        hands anything else on; a heartbeat with a bad payload is still one.
        """
        if not topic.endswith('/heartbeat'):
            return False
        namespace = topic[: -len('/heartbeat')]
        try:
            data = json.loads(payload)
        except (TypeError, ValueError):
            return True
        if not isinstance(data, dict):
            return True
        # The sender's stamp is another machine's clock; staleness is judged
        # on ours, so keep the arrival time.
        self._heartbeat[namespace] = now
        return True

    def heartbeat_fresh(self, namespace: str, now: float) -> bool:
        """True while the vehicle's own heartbeat is under ``stale_s`` old."""
        stamp = self._heartbeat.get(namespace)
        if stamp is None:
            return False
        return (now - stamp) <= self.stale_s

    def observe(self, stick_topic: str, document: object, now: float) -> tuple[list[tuple[str, str]], list[str]]:
        """Return ``(publishes, warnings)``.

        ``publishes`` is a list of ``(mqtt_topic, payload)``.
        """
        publishes: list[tuple[str, str]] = []
        warnings: list[str] = []
        if not isinstance(document, dict):
            return publishes, warnings
        for contact in document.get('contacts') or []:
            if not isinstance(contact, dict):
                continue
            name = contact.get('agent')
            agent = self.agents_by_name.get(name)
            if agent is None:
                warnings.append(f'unknown agent {name}')
                continue
            namespace = vehicle_namespace(
                stick_topic, contact.get('surface_unit') or '', agent)
            if namespace is None:
                warnings.append(f'no namespace for {name} from {stick_topic}')
                continue
            if self.heartbeat_fresh(namespace, now):
                continue
            cluster = contact.get('cluster') or ''
            event = self._open.get(namespace)
            if event is not None and (now - event.time) <= self.cluster_window_s:
                if event.cluster == cluster:
                    continue
                warnings.append(
                    f'{name} broadcast disagreed inside {self.cluster_window_s:.1f}s; kept the first')
                continue
            self._open[namespace] = _OpenBroadcast(time=now, cluster=cluster)
            for suffix, payload in sensor_payloads(contact.get('telemetry')):
                publishes.append((f'{namespace}/{suffix}', payload))
        return publishes, warnings
