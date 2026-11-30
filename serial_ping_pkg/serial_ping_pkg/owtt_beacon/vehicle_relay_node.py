"""Copy heard telemetry onto the underwater agent's WARA-PS sensors.

Sticks publish ``sensor/acoustic``. This is the one MQTT client that writes
``sensor/position``, ``sensor/depth``, and ``sensor/speed`` on the vehicle
namespace, and only while that vehicle's heartbeat is stale.
"""

import json

from rclpy.node import Node

from serial_ping_pkg.common.node_clock import node_seconds
from serial_ping_pkg.owtt_beacon.acoustic_sensor import HEARTBEAT_SUBSCRIPTION, STICK_ACOUSTIC_SUBSCRIPTION
from serial_ping_pkg.owtt_beacon.agent_map import DEFAULT_BEACON_MODEM_ID, DEFAULT_BEACON_NAME, build_agent_tables
from serial_ping_pkg.owtt_beacon.contact_relay import DEFAULT_CLUSTER_WINDOW_S, DEFAULT_STALE_S, ContactRelay
from serial_ping_pkg.owtt_beacon.mqtt_helper import MqttClient
from serial_ping_pkg.utils import load_yaml_config


class VehicleRelay:
    """MQTT messages in, the agent's sensor topics out, through one ContactRelay."""

    def __init__(self, node: Node, relay: ContactRelay, mqtt: MqttClient, qos: int) -> None:
        """Publish through ``mqtt`` at ``qos``; ``node`` gives the clock and the log."""
        self._node = node
        self._relay = relay
        self._mqtt = mqtt
        self._qos = qos

    def on_message(self, topic: str, payload: str) -> None:
        """A heartbeat or a stick's acoustic document, from the MQTT thread."""
        now = node_seconds(self._node)
        if self._relay.note_heartbeat(topic, payload, now):
            return
        try:
            document = json.loads(payload)
        except (TypeError, ValueError):
            self._node.get_logger().warning(
                f'Bad acoustic document on {topic}', throttle_duration_sec=5.0)
            return
        publishes, warnings = self._relay.observe(topic, document, now)
        for warning in warnings:
            self._node.get_logger().warning(warning, throttle_duration_sec=5.0)
        for mqtt_topic, body in publishes:
            self._mqtt.publish(mqtt_topic, body, qos=self._qos)
            self._node.get_logger().info(f'-> {mqtt_topic}')


def main(args: list[str] | None = None) -> None:
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor

    rclpy.init(args=args)
    node = Node('owtt_vehicle_relay')
    beacon_name = node.declare_parameter('beacon.name', DEFAULT_BEACON_NAME).get_parameter_value().string_value
    # Modem ids tolerate ros2 launch coercion (str '069', int 69): dynamically typed, normalised on read.
    id_desc = ParameterDescriptor(dynamic_typing=True)
    beacon_modem = node.declare_parameter('beacon.modem_id', DEFAULT_BEACON_MODEM_ID, id_desc).value
    # The agent table is shared data, not this node's parameters: it stays in the stack's yaml.
    config = load_yaml_config('serial_ping_pkg', 'owtt_beacon/owtt_beacon_config.yaml')
    agents_by_name, _by_modem = build_agent_tables(config, beacon_name, beacon_modem)
    relay = ContactRelay(
        agents_by_name,
        stale_s=node.declare_parameter('relay.stale_s', DEFAULT_STALE_S).get_parameter_value().double_value,
        cluster_window_s=node.declare_parameter(
            'relay.cluster_window_s', DEFAULT_CLUSTER_WINDOW_S).get_parameter_value().double_value,
    )
    # An empty host or port 0 is MqttClient's default broker.
    host = node.declare_parameter('mqtt.host', '').get_parameter_value().string_value
    port = node.declare_parameter('mqtt.port', 0).get_parameter_value().integer_value
    keepalive = node.declare_parameter('mqtt.keepalive', 30).get_parameter_value().integer_value
    username = node.declare_parameter('mqtt.username', '').get_parameter_value().string_value
    password = node.declare_parameter('mqtt.password', '').get_parameter_value().string_value
    mqtt = MqttClient(
        host, port, keepalive=keepalive,
        username=(username or None), password=(password or None),
        client_id='owtt_vehicle_relay', logger=node.get_logger())
    qos = node.declare_parameter('mqtt.qos', 0).get_parameter_value().integer_value

    handler = VehicleRelay(node, relay, mqtt, qos)
    mqtt.set_message_handler(handler.on_message)
    mqtt.add_subscription(STICK_ACOUSTIC_SUBSCRIPTION)
    mqtt.add_subscription(HEARTBEAT_SUBSCRIPTION)
    mqtt.start()
    names = ', '.join(agent.name for agent in agents_by_name.values()) or 'none'
    node.get_logger().info(
        f'Vehicle relay up for {names}. Acoustic {STICK_ACOUSTIC_SUBSCRIPTION}. '
        f'Heartbeats {HEARTBEAT_SUBSCRIPTION}.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        mqtt.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
