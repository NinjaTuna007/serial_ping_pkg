"""A ``NodeLogger`` for tests: keeps every (level, message) so a test can check what was said."""


# The levels the logger records, named as its methods are.
_LEVELS = ('debug', 'info', 'warning', 'error')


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

    def warning(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Keep a warning."""
        self.lines.append(('warning', message))

    def error(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Keep an error line."""
        self.lines.append(('error', message))

    def messages(self, level: str | None = None) -> list[str]:
        """The messages said at ``level`` ('debug', 'info', 'warning', 'error'), or at any level for None, oldest first.

        Raises ``ValueError`` on any other level, so a typo such as 'warn'
        cannot make an assertion pass on an empty list.
        """
        if level is not None and level not in _LEVELS:
            raise ValueError(f'unknown log level {level!r}; use one of {_LEVELS}')
        return [message for said_level, message in self.lines if level is None or said_level == level]

    def said(self, level: str, text: str) -> bool:
        """True when some ``level`` line contains ``text``."""
        return any(text in message for message in self.messages(level))
