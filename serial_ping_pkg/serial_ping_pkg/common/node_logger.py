"""What the package's pure classes need from a logger.

The pure classes (no rclpy) take their logger as an argument: a node passes
its own ``get_logger()``, tests pass a recorder. ``NodeLogger`` is the part of
rclpy's node logger they use, so either fits.
"""

from typing import Protocol, runtime_checkable


@runtime_checkable
class NodeLogger(Protocol):
    """Four levels; each takes rclpy's ``throttle_duration_sec`` keyword (s between repeats)."""

    def debug(self, message: str, *, throttle_duration_sec: float = ...) -> object:
        """Log at debug level."""

    def info(self, message: str, *, throttle_duration_sec: float = ...) -> object:
        """Log at info level."""

    def warning(self, message: str, *, throttle_duration_sec: float = ...) -> object:
        """Log at warning level."""

    def error(self, message: str, *, throttle_duration_sec: float = ...) -> object:
        """Log at error level."""
