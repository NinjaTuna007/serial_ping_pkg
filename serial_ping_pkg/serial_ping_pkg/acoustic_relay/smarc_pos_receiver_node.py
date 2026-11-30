"""Acoustic-relay position receiver node, one per relayed vehicle.

Reads ``#B<modem-id(3)><num_chars(2)><data>`` broadcast frames off the modem,
decodes them via ``acoustic_relay.pos_protocol.parse_pos_broadcast``, and
republishes the position (and depth/heading when present) of the one vehicle
whose modem id is ``modem_id``. Frames from other modems belong to the other
receivers on the same driver and are skipped.

The launch puts the node in the relayed vehicle's namespace (``relay_lolo``,
``relay_sam``), so the outputs are the smarc topics of that relay agent.

The modem link is owned by the ``succorfish_driver`` node; this node never opens
a serial port -- inbound lines arrive via the driver's ``RX`` topic.

Published topics (relative to the namespace):
- ``smarc/latlon`` (``geographic_msgs/GeoPoint``) -- received position.
- ``smarc/depth`` and ``smarc/heading`` (``std_msgs/Float32``) -- when the
  frame carries them.

Subscribed topics:
- the driver's ``RX`` topic (``succorfish_msgs/SerialLine``) -- inbound modem lines.
"""

from geographic_msgs.msg import GeoPoint
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from smarc_msgs.msg import Topics
from std_msgs.msg import Float32

from serial_ping_pkg.acoustic_relay.pos_protocol import parse_pos_broadcast
from serial_ping_pkg.common.driver_client import DriverClient
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.tuper_owtt.teensy_interface import normalize_modem_id
from serial_ping_pkg.utils import load_yaml_config


class SmarcPosReceiverNode(Node):
    """One relayed vehicle's ``#B`` position frames in, its smarc position topics out."""

    def __init__(self) -> None:
        super().__init__('smarc_pos_receiver_node')

        config = load_yaml_config('serial_ping_pkg', 'acoustic_relay/acoustic_relay_config.yaml')
        pos_receiver_cfg = config.get('pos_receiver', {})
        # Dynamic type: ros2 launch turns '007' into the int 7.
        self.declare_parameter(
            'modem_id',
            pos_receiver_cfg.get('modem_id', 7),
            ParameterDescriptor(dynamic_typing=True))
        self.modem_id = normalize_modem_id(self.get_parameter('modem_id').value)

        self.latlon_pub = self.create_publisher(GeoPoint, Topics.POS_LATLON_TOPIC, 10)
        self.depth_pub = self.create_publisher(Float32, Topics.DEPTH_TOPIC, 10)
        self.heading_pub = self.create_publisher(Float32, Topics.HEADING_TOPIC, 10)
        self.get_logger().info(
            f"Relaying modem {self.modem_id} to {self.latlon_pub.topic_name}, "
            f"{self.depth_pub.topic_name}, {self.heading_pub.topic_name}")

        # Receive modem lines from the succorfish_driver (no direct serial).
        self.driver = DriverClient(self, on_line=self.parse_message)

    def parse_message(self, line: str) -> None:
        """A modem line from the driver: publish it when it is this vehicle's position frame."""
        line = line.strip()
        if not line:
            return
        self.get_logger().info(f"Received line: {line}")
        # Expecting: #B<modem-id(3)><num_chars(2)><data>
        parsed = parse_pos_broadcast(line)
        if parsed is None:
            self.get_logger().warning(f"Invalid or malformed position broadcast: {line}")
            return
        modem_id, lat, lon, depth, heading = parsed
        if modem_id != self.modem_id:
            # Another receiver on this driver relays that vehicle.
            return

        msg = GeoPoint()
        msg.latitude = lat
        msg.longitude = lon
        # GeoPoint altitude is up from the surface, depth is down. No depth in the
        # frame: depth unknown, publish 0 not NaN, because the WARA-PS bridge
        # turns smarc/latlon into JSON.
        msg.altitude = 0.0 if depth is None else -float(depth)
        self.latlon_pub.publish(msg)
        self.get_logger().info(
            f"Modem {modem_id}: lat={msg.latitude}, lon={msg.longitude}"
            + (f", depth={depth}" if depth is not None else '')
            + (f", heading={heading}" if heading is not None else ''))
        if depth is not None:
            self.depth_pub.publish(Float32(data=float(depth)))
        if heading is not None:
            self.heading_pub.publish(Float32(data=float(heading)))


def main(args: list[str] | None = None) -> None:
    run_node(SmarcPosReceiverNode, args=args)


if __name__ == '__main__':
    main()
