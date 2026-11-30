"""The signal-safe spin loop every single-threaded node in the package runs in.

rclpy's default signal handlers shut the context down the instant a signal
arrives, and ``ros2 launch`` escalates with repeated SIGINTs while a process is
tearing down. Both surface as a ``KeyboardInterrupt`` traceback mid-shutdown,
and a node that must publish one last command on its way out (the OWTT nodes
put the Teensy back in WIRE mode) would find its publisher already gone.

``run_node`` instead disables rclpy's signal handling and drives the spin
itself with a handler that only sets a stop flag. The first signal ends the
loop, repeats are no-ops, and the rclpy context is still alive when
``before_shutdown`` runs.
"""

import signal
from collections.abc import Callable
from typing import TypeVar

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

NodeType = TypeVar('NodeType', bound=Node)

# How long one spin_once waits, so a stop flag set by a signal is seen promptly.
_SPIN_PERIOD_S = 0.1


def run_node(
    node_factory: Callable[[], NodeType],
    args: list[str] | None = None,
    before_shutdown: Callable[[NodeType], None] | None = None,
) -> None:
    """Init rclpy, build the node, spin it until SIGINT/SIGTERM, then tear down.

    ``before_shutdown(node)`` runs after the spin ends, also on an exception,
    while the node and the rclpy context still work, so it can still publish.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stop = False

    def _request_stop(signum: int, frame: object) -> None:
        nonlocal stop
        stop = True

    try:
        node = node_factory()
        # Installed once the node exists. A signal while it is built runs no
        # hook: a SIGINT is a plain KeyboardInterrupt and lands in the except
        # below with node still None, a SIGTERM ends the process.
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                signal.signal(sig, _request_stop)
            except (ValueError, OSError):
                # Not on the main thread; rare for a node entry point.
                pass
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=_SPIN_PERIOD_S)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if before_shutdown is not None:
                # A failing hook must not skip the teardown below or hide
                # the exception that ended the loop.
                try:
                    before_shutdown(node)
                except Exception as exc:
                    node.get_logger().error(f'Shutdown hook failed: {exc}')
            try:
                node.destroy_node()
            except Exception:
                pass
        if rclpy.ok():
            rclpy.shutdown()
