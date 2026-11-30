"""Small, version-robust paho-mqtt wrapper used by the OWTT beacon nodes.

Both the surface units (publish range reports) and the inference node
(subscribe to them) talk to an MQTT broker directly, mirroring the smarc2
``str_json_mqtt_bridge`` convention of sending JSON strings as the payload.

This wraps paho-mqtt so that:
  * it works with both paho-mqtt 1.x and 2.x (callback API v1),
  * connection is non-blocking and auto-reconnects (``connect_async`` +
    ``loop_start``), so nodes start even if the broker is down,
  * subscriptions are re-applied on every (re)connect.
"""

from collections.abc import Callable

import paho.mqtt.client as mqtt

from serial_ping_pkg.common.node_logger import NodeLogger


def _make_client(client_id: str) -> mqtt.Client:
    """Construct an mqtt.Client using the v1 callback API on paho 1.x or 2.x."""
    try:
        # paho-mqtt >= 2.0 requires an explicit callback API version.
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id=client_id)
    except (AttributeError, TypeError):
        return mqtt.Client(client_id=client_id)


# The smarc / WARA-PS broker, used when a node is given no broker. Nodes pass
# an empty host or port 0 through to MqttClient to mean "this default".
DEFAULT_BROKER_HOST = '20.240.40.232'
DEFAULT_BROKER_PORT = 1884


class MqttClient:
    """Thin convenience wrapper around an auto-reconnecting paho client."""

    def __init__(self, host: str, port: int, keepalive: int = 30, username: str | None = None,
                 password: str | None = None, client_id: str = "", *, logger: NodeLogger) -> None:
        """Set up the paho client for ``host:port``; nothing connects until ``start``. Logs go to ``logger``.

        An empty ``host`` or a ``port`` of 0 is the default broker (``DEFAULT_BROKER_HOST``/``_PORT``).
        """
        self.host = host or DEFAULT_BROKER_HOST
        self.port = int(port) or DEFAULT_BROKER_PORT
        self.keepalive = int(keepalive)
        self.logger = logger
        self.connected = False

        self._subscriptions: list[tuple[str, int]] = []                  # (topic, qos)
        self._message_handler: Callable[[str, str], None] | None = None   # (topic, payload)

        self._client = _make_client(client_id)
        if username:
            self._client.username_pw_set(username, password or None)
        self._client.on_connect = self._on_connect
        self._client.on_disconnect = self._on_disconnect
        self._client.on_message = self._on_message

    # ------------------------------------------------------------------ lifecycle
    def set_message_handler(self, handler: Callable[[str, str], None]) -> None:
        """Register ``handler(topic: str, payload: str)`` for incoming messages."""
        self._message_handler = handler

    def add_subscription(self, topic: str, qos: int = 0) -> None:
        """Register a subscription; applied now if connected, else on connect."""
        self._subscriptions.append((topic, qos))
        if self.connected:
            self._client.subscribe(topic, qos)

    def start(self) -> None:
        """Begin connecting (non-blocking) and run the network loop in a thread."""
        # Each message logs from its own line: rclpy keys a logger call on its
        # caller location and raises if one location changes severity, which
        # in a paho callback would kill the client thread (no auto-reconnect).
        self.logger.info(f"[mqtt] connecting to {self.host}:{self.port}")
        try:
            self._client.connect_async(self.host, self.port, self.keepalive)
        except Exception as e:  # pragma: no cover - DNS/socket setup
            self.logger.warning(f"[mqtt] connect_async failed: {e}")
        self._client.loop_start()

    def stop(self) -> None:
        """Disconnect and stop the network thread; errors on the way down are ignored."""
        try:
            self._client.disconnect()
        except Exception:
            pass
        try:
            self._client.loop_stop()
        except Exception:
            pass

    def publish(self, topic: str, payload: str, qos: int = 0, retain: bool = False) -> mqtt.MQTTMessageInfo:
        """Queue ``payload`` on ``topic``; paho sends it from its thread (and later, if disconnected)."""
        return self._client.publish(topic, payload, qos=qos, retain=retain)

    # ------------------------------------------------------------------ callbacks
    def _on_connect(self, client: mqtt.Client, userdata: object, flags: dict, rc: int) -> None:
        self.connected = (rc == 0)
        if rc == 0:
            self.logger.info("[mqtt] connected")
            for topic, qos in self._subscriptions:
                client.subscribe(topic, qos)
        else:
            self.logger.warning(f"[mqtt] connect failed (rc={rc})")

    def _on_disconnect(self, client: mqtt.Client, userdata: object, rc: int) -> None:
        self.connected = False
        self.logger.warning(f"[mqtt] disconnected (rc={rc}); will auto-reconnect")

    def _on_message(self, client: mqtt.Client, userdata: object, msg: mqtt.MQTTMessage) -> None:
        if self._message_handler is None:
            return
        try:
            payload = msg.payload.decode('utf-8', errors='ignore')
        except Exception:
            return
        try:
            self._message_handler(msg.topic, payload)
        except Exception as e:  # never let a bad message kill the loop thread
            self.logger.error(f"[mqtt] message handler error on {msg.topic}: {e}")
