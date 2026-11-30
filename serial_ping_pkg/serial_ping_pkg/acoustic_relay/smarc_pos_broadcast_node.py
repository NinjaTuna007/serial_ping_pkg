"""Acoustic-relay position broadcaster node.

Subscribes to one robot's SMARC navigation topics (lat/lon, depth, heading) and
broadcasts a compact ``$B`` position frame over the acoustic modem on each fresh
latlon update (rate-limited to once every ~3 s). The frame is built by
``acoustic_relay.pos_protocol.build_pos_broadcast`` and is decoded on the other
side by ``smarc_pos_receiver_node``.

The modem link is owned by the ``succorfish_driver`` node; this node never opens
a serial port -- it publishes each frame to the driver's ``TX`` topic.

The launch puts the node in the robot's namespace; topics are relative to it.

Published topics: none on ROS (frames go out over the driver's ``TX`` topic).

Subscribed topics:
- ``smarc/latlon`` (``geographic_msgs/GeoPoint``) -- triggers a broadcast.
- ``smarc/depth`` (``std_msgs/Float32``) -- latest depth, cached.
- ``smarc/heading`` (``std_msgs/Float32``) -- latest heading, cached.

A frame carries depth once a real depth sample has arrived, and heading once
a heading and a depth have: the fields are positional, so a heading cannot go
without a depth. Until then they are left out rather than sent as 0.
"""
from rclpy.node import Node
from rclpy.time import Time

from serial_ping_pkg.common.spin import run_node
from geographic_msgs.msg import GeoPoint
from smarc_msgs.msg import Topics
from std_msgs.msg import Float32
from serial_ping_pkg.common.driver_client import DriverClient
from serial_ping_pkg.acoustic_relay.pos_protocol import build_pos_broadcast

# At most one broadcast this often (node clock), so a fast latlon topic does
# not flood the acoustic channel the other modems share.
_MIN_BROADCAST_GAP_S = 3.0


class SmarcPosBroadcastNode(Node):
    """One robot's position, depth and heading out over the modem as a ``$B`` frame."""

    def __init__(self) -> None:
        super().__init__('smarc_pos_broadcast_node')

        # Broadcast frames through the succorfish_driver (no direct serial).
        self.driver = DriverClient(self)

        # None until the first broadcast, so the first fix goes out at once.
        self.last_msg_time: Time | None = None
        self.subscription = self.create_subscription(
            GeoPoint,
            Topics.POS_LATLON_TOPIC,
            self.latlon_callback,
            10
        )
        self.get_logger().info(f"Subscribing to {self.subscription.topic_name}")

        self.latest_depth: float | None = None
        depth_sub = self.create_subscription(
            Float32,
            Topics.DEPTH_TOPIC,
            self.depth_callback,
            10
        )
        self.get_logger().info(f"Subscribing to {depth_sub.topic_name} for depth")

        self.latest_heading: int | None = None  # integer degrees
        heading_sub = self.create_subscription(
            Float32,
            Topics.HEADING_TOPIC,
            self.heading_callback,
            10
        )
        self.get_logger().info(f"Subscribing to {heading_sub.topic_name} for heading")

    def depth_callback(self, msg: Float32) -> None:
        self.latest_depth = msg.data

    def heading_callback(self, msg: Float32) -> None:
        self.latest_heading = int(round(msg.data))

    def latlon_callback(self, msg: GeoPoint) -> None:
        """A fresh fix: broadcast it with the latest depth and heading, unless one went out too recently."""
        current_time = self.get_clock().now()
        if (self.last_msg_time is not None
                and (current_time - self.last_msg_time).nanoseconds < _MIN_BROADCAST_GAP_S * 1e9):
            return
        self.last_msg_time = current_time
        if self.latest_heading is not None and self.latest_depth is None:
            self.get_logger().warning(
                "Heading is published but depth is not; the frame carries no heading "
                "until a depth arrives (the fields are positional).", once=True)
        out_str = build_pos_broadcast(
            msg.latitude, msg.longitude, self.latest_depth, self.latest_heading)
        try:
            self.driver.write(out_str)
            self.get_logger().info(f"Broadcasted: {out_str}")
        except Exception as e:
            self.get_logger().error(f"Failed to broadcast: {e}")


def main(args: list[str] | None = None) -> None:
    run_node(SmarcPosBroadcastNode, args=args)


if __name__ == '__main__':
    main()
