"""The test logger and rclpy's node logger both fit ``NodeLogger``."""

import rclpy.logging

from serial_ping_pkg.common.node_logger import NodeLogger

from recording_logger import RecordingLogger


def test_rclpy_logger_and_recording_logger_are_node_loggers() -> None:
    """The pure classes take either; runtime_checkable checks the four methods are there."""
    assert isinstance(rclpy.logging.get_logger('node_logger_test'), NodeLogger)
    assert isinstance(RecordingLogger(), NodeLogger)
