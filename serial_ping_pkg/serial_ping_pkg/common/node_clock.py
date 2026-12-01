"""Time on the node clock, for anything that times the world.

The node clock is sim time under ``use_sim_time`` and wall time otherwise, so
acoustic timeouts, freshness and dead-reckoning follow the world the robot is
in, not the laptop. Waiting for a process to appear on the graph is laptop
time and does not belong here.
"""

import threading

from builtin_interfaces.msg import Time
from rclpy.node import Node

# Event.wait only knows the wall clock, so a node-clock wait polls it in
# slices this long.
POLL_S = 0.05


def node_seconds(node: Node) -> float:
    """Node-clock time in seconds."""
    return node.get_clock().now().nanoseconds * 1e-9


def stamp_seconds(stamp: Time) -> float:
    """A message stamp in seconds, on whatever clock stamped it."""
    return stamp.sec + stamp.nanosec * 1e-9


def wait_on_node_clock(node: Node, event: threading.Event, seconds: float) -> bool:
    """Wait up to ``seconds`` of node-clock time for ``event``; True if it was set."""
    deadline = node_seconds(node) + seconds
    while node_seconds(node) < deadline:
        if event.wait(timeout=POLL_S):
            return True
    return event.is_set()
