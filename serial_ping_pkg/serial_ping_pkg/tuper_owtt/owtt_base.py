"""Shared base for the OWTT nodes that configure the Teensy through succorfish_driver.

The ``succorfish_driver`` node owns the Teensy/modem port; every command and
response travels over its ROS interface (``common.driver_client.DriverClient``).
The Teensy goes back to WIRE mode (``$YW``) when a node goes away, in two ways:

  * ``connect_driver`` registers ``$YW`` as the driver's shutdown command. The
    driver holds the port longest and sends it when it exits, so that is the
    guarantee, whatever ended this node.
  * ``common.spin.run_node`` calls ``to_wire_mode`` as its ``before_shutdown``
    hook, after the spin ends and while rclpy can still publish, so a node that
    stops while the driver stays up hands the Teensy back at once.

Only a driver that is down (or killed with it) can skip both.
"""

import random
import time
from collections.abc import Callable

import rclpy
from builtin_interfaces.msg import Time
from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from rclpy.timer import Timer

from serial_ping_pkg.common.broadcast_slot import BroadcastSlot, quiet_at
from serial_ping_pkg.common.driver_client import DriverClient
from serial_ping_pkg.common.node_clock import node_seconds
from serial_ping_pkg.tuper_owtt import teensy_interface as ti

# How often the startup wait looks at the graph, and the shutdown flush spins.
_POLL_S = 0.05
# How long to_wire_mode spins so DDS can hand $YW to the driver before the
# node goes; the driver's own shutdown command is the real guarantee.
_WIRE_FLUSH_S = 0.5
# A $Y started in the last second before a leader broadcast gets
# #E,Y,ADDR_TIMEOUT: the modem is about to go deaf for the broadcast
# (HIL 2026-11-30). The first $Y and every retry leave this much clear.
_CONFIG_QUIET_AHEAD_S = 1.0


class WireSafeSerialNode(Node):
    """Base node that talks to the Teensy through the driver and hands it back to WIRE when it goes."""

    # Teensy only keeps a $Y pending for ~1–5 s waiting for modem #A<id>.
    # Resend after that window so a slow/missed ACK cannot leave us stuck in
    # WIRE while ROS falsely believes configuration succeeded.
    CONFIG_RETRY_PERIOD_S = 6.0
    # Up to this much is added at random to a retry that keeps out of a
    # leader's broadcast, so it does not keep the same phase against it.
    CONFIG_RETRY_JITTER_S = 1.0

    def __init__(self, name: str) -> None:
        """A node called ``name``, with no driver until ``connect_driver``."""
        super().__init__(name)
        self.driver: DriverClient | None = None
        # This node's modem address; used in the $Y config command. Subclasses
        # overwrite it from their parameters before connect_driver.
        self.own_modem_id = '001'
        self.config_confirmed = True  # True until a $Y retry loop is armed
        self._config_cmd = ''
        self._expected_ok_prefix = ''
        self._config_retry_timer: Timer | None = None
        self._config_slot: BroadcastSlot | None = None
        self._config_sent = False

    def declare_teensy_mode(self, role: ti.TeensyMode) -> ti.TeensyMode:
        """Declare ``teensy.mode`` (default ``role``) and return it as a TeensyMode.

        A node configures its Teensy only as its own ``role`` or as WIRE (passive,
        transparent), so any other word raises here, before the Teensy is touched.
        """
        word = self.declare_parameter('teensy.mode', role.value).get_parameter_value().string_value.lower()
        if word not in (role.value, ti.TeensyMode.WIRE.value):
            raise ValueError(
                f"teensy.mode must be '{role.value}' or '{ti.TeensyMode.WIRE.value}', got '{word}'.")
        return ti.TeensyMode(word)

    def connect_driver(self, on_line: Callable[[str], None] | None = None,
                       on_status: Callable[[bool], None] | None = None,
                       on_frame: Callable[[bytes, Time], None] | None = None,
                       callback_group: CallbackGroup | None = None,
                       wait_timeout: float | None = None) -> DriverClient:
        """Create the ``DriverClient``. Call once, after params are read.

        ``on_line`` (if given) receives every inbound *text* serial line;
        write-only nodes leave it ``None``. ``on_frame`` receives raw
        ``#B``/``#U`` frames (and every other UART record) as bytes — needed
        when the payload may contain CR/LF.

        These nodes send a critical ``$Y`` config command at startup, which would
        be lost if the driver's subscription is not yet matched. When
        ``wait_timeout`` is given, block (up to that many seconds) for the
        driver's ``SendCommand`` service so topic discovery has time to settle;
        if it never appears we warn and carry on (the node still runs).
        """
        self.driver = DriverClient(
            self, on_line=on_line, on_status=on_status, on_frame=on_frame,
            callback_group=callback_group)
        # Register wire-mode as the driver's on-exit command, so the Teensy is
        # returned to WIRE even if the driver outlives us or we are torn down
        # together (the driver is the guaranteed last holder of the open port).
        self.driver.register_shutdown_command(
            ti.build_config_command(ti.TeensyMode.WIRE, self.own_modem_id))
        if wait_timeout is not None:
            if self.driver.wait_for_driver(timeout_sec=wait_timeout):
                # The service being up does not mean our tx publisher has
                # matched the driver's subscription yet; the first config
                # command would be dropped. Wait for the match (the laptop's
                # clock: this waits for a process on the graph, not the world).
                deadline = time.monotonic() + wait_timeout
                # Graph matching happens in the middleware; no spin needed.
                while (self.driver.tx_pub.get_subscription_count() == 0
                       and time.monotonic() < deadline):
                    time.sleep(_POLL_S)
                if self.driver.tx_pub.get_subscription_count() == 0:
                    self.get_logger().warning(
                        "succorfish_driver is up but has not matched our tx "
                        "publisher; the first config command may be dropped.")
            else:
                self.get_logger().warning(
                    "succorfish_driver not detected yet; startup commands may be "
                    "dropped until it comes up.")
        return self.driver

    def send_command(self, cmd: str | bytes | bytearray | memoryview) -> None:
        """Publish a command to the driver.

        ``bytes`` go out on ``tx_bytes`` (no terminator) so a binary ``$B``
        payload is not UTF-8 encoded. Strings still use ``tx`` (driver appends
        CRLF); the Teensy length-prefix assembler treats a trailing CRLF after
        ``$B``/``$U`` as an empty skip.
        """
        if isinstance(cmd, (bytes, bytearray, memoryview)):
            raw = bytes(cmd)
            self.get_logger().info(f"-> Teensy bytes: {raw!r}", throttle_duration_sec=1.0)
            if self.driver is not None:
                self.driver.write_bytes(raw)
            return
        self.get_logger().info(f"-> Teensy: {cmd!r}")
        if self.driver is not None:
            self.driver.write(cmd)

    def arm_config_retry(self, config_cmd: str, slot: BroadcastSlot | None = None) -> None:
        """Send ``config_cmd`` and resend until ``#Y,OK,<own_id>`` is seen.

        The modem-address line ``#A<id>`` alone is *not* enough: the Teensy
        aborts a pending ``$Y`` after ``CONFIG_ADDR_TIMEOUT`` and stays in the
        previous mode, while a late ``#A`` can still be forwarded to ROS.
        ``#Y,OK,...`` is emitted only after the mode is actually applied.

        ``slot`` is the leader schedule this node's modem hears. Its modem
        answers the Teensy's address query late while it hears a leader, so
        the first ``$Y`` and each retry are kept out of that window, with
        ``_CONFIG_QUIET_AHEAD_S`` clear before the next broadcast. The caller
        hands the leader frames it hears to ``slot.note_leader_frame``, so the
        window follows them. A retry is also jittered. A node that hears no
        leader passes None and sends at once, then retries every
        ``CONFIG_RETRY_PERIOD_S``.
        """
        own = str(self.own_modem_id).zfill(3)
        self._config_cmd = config_cmd
        self._expected_ok_prefix = f'#Y,OK,{own}'
        self._config_slot = slot
        self.config_confirmed = False
        self._config_sent = False
        self._arm_config_timer(node_seconds(self))
        plan = f'every {self.CONFIG_RETRY_PERIOD_S:.1f}s'
        if slot is not None:
            plan = (
                f"about {plan}, the first one included, with "
                f"{_CONFIG_QUIET_AHEAD_S:.0f}s clear of the next leader broadcast")
        self.get_logger().info(
            f"Waiting for Teensy mode apply ({self._expected_ok_prefix}…); "
            f"will send $Y {plan} until confirmed.")

    def _arm_config_timer(self, earliest_s: float) -> None:
        """Send the ``$Y`` at ``earliest_s``, or once the leader window allows it.

        A delay of zero sends now and arms the following retry. The timer is
        one-shot: its callback cancels it. Time is the node clock.
        """
        if self._config_retry_timer is not None:
            self._config_retry_timer.cancel()
            self.destroy_timer(self._config_retry_timer)
            self._config_retry_timer = None
        now_s = node_seconds(self)
        send_s = earliest_s
        # Once confirmed the round sends nothing, so there is nothing to slot.
        if self._config_slot is not None and not self.config_confirmed:
            try:
                send_s = quiet_at(self._config_slot, earliest_s, _CONFIG_QUIET_AHEAD_S)
            except ValueError as exc:
                # Before the first $Y this is the schedule itself: refuse to start.
                if not self._config_sent:
                    raise
                # Later it is a long leader frame heard since, which leaves no
                # clear second: go when its window ends, as acoustic_cmd does.
                send_s = quiet_at(self._config_slot, earliest_s)
                self.get_logger().error(
                    f"{exc}; sending the $Y retry when the broadcast ends, without the clear second.")
        delay_s = send_s - now_s
        if delay_s <= 0.0:
            self._send_config_if_needed()
            self._schedule_config_retry()
            return
        self._config_retry_timer = self.create_timer(delay_s, self._on_config_timer)

    def _on_config_timer(self) -> None:
        """The armed instant has arrived: send, then arm the next retry.

        Keeps running after ``#Y,OK``: a later ``#E,Y`` clears the confirm,
        and the next round sends the ``$Y`` again.
        """
        if self._config_retry_timer is not None:
            self._config_retry_timer.cancel()
            self.destroy_timer(self._config_retry_timer)
            self._config_retry_timer = None
        self._send_config_if_needed()
        self._schedule_config_retry()

    def _send_config_if_needed(self) -> None:
        """Send the pending ``$Y`` unless ``#Y,OK`` has already confirmed it."""
        if self.config_confirmed or not self._config_cmd:
            return
        if self._config_sent:
            self.get_logger().warning(f"Retrying {self._config_cmd!r}")
        self._config_sent = True
        self.send_command(self._config_cmd)

    def _schedule_config_retry(self) -> None:
        """Arm the next ``$Y`` one period from now, jittered when a leader is on the air.

        6 s is a multiple of interval 2, so at interval 2 every retry hit the
        leader's broadcast and got #E,Y,ADDR_TIMEOUT (HIL 2026-11-30, ~40 in
        a row). Jitter breaks the phase; quiet_at keeps the result out of the
        window and clear of the next broadcast.
        """
        earliest_s = node_seconds(self) + self.CONFIG_RETRY_PERIOD_S
        if self._config_slot is not None:
            earliest_s += random.uniform(0.0, self.CONFIG_RETRY_JITTER_S)
        self._arm_config_timer(earliest_s)

    def handle_config_line(self, line: str) -> bool:
        """Process Teensy config traffic. Returns True if the line was consumed."""
        if not line:
            return False
        if line.startswith('#E,Y,'):
            # ADDR_TIMEOUT / BUSY / ADDRESS_REJECTED / BAD_*: keep retrying.
            self.get_logger().warning(f"Teensy config error: {line}")
            self.config_confirmed = False
            return True
        if self._expected_ok_prefix and line.startswith(self._expected_ok_prefix):
            if not self.config_confirmed:
                self.config_confirmed = True
                self.get_logger().info(f"Teensy config confirmed: {line}")
            return True
        if line.startswith('#A'):
            # Modem address ACK only — mode apply still pending / may have aborted.
            self.get_logger().info(f"Modem address ACK (not mode apply): {line}")
            return True
        return False

    def to_wire_mode(self) -> None:
        """Ask the driver to put the Teensy in ``$YW`` now; ``run_node``'s shutdown hook."""
        if self.driver is None:
            return
        self.driver.write(ti.build_config_command(ti.TeensyMode.WIRE, self.own_modem_id))
        # Give DDS a window to hand the command to the driver before main()
        # destroys this node and its publisher. Best effort: the driver's
        # registered shutdown command is the guarantee, so the window is short.
        if rclpy.ok():
            deadline = time.time() + _WIRE_FLUSH_S
            while time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=_POLL_S)
        self.get_logger().info("Requested Teensy WIRE mode on shutdown.")
