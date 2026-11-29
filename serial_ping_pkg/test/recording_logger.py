"""A ``NodeLogger`` for tests: keeps every (level, message) so a test can check what was said."""


class RecordingLogger:
    """Stands in for a node's logger; takes rclpy's throttle keyword and ignores it (every line is kept)."""

    def __init__(self) -> None:
        """Start with nothing said."""
        self.lines: list[tuple[str, str]] = []

    def debug(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Keep a debug line."""
        self.lines.append(('debug', message))

    def info(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Keep an info line."""
        self.lines.append(('info', message))

    def warn(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Keep a warning."""
        self.lines.append(('warn', message))

    def error(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Keep an error line."""
        self.lines.append(('error', message))

    def messages(self, level: str | None = None) -> list[str]:
        """The messages said at ``level`` ('debug', 'info', 'warn', 'error'), or at any level for None, oldest first."""
        return [message for said_level, message in self.lines if level is None or said_level == level]

    def said(self, level: str, text: str) -> bool:
        """True when some ``level`` line contains ``text``."""
        return any(text in message for message in self.messages(level))
