"""Listen for acoustic commands, and transmit them.

Bringup starts this node once, in its own window, beside the driver.
It advertises the ``acoustic_command`` service in that namespace.
Ranging and beacon launches do not start a second copy.

Targeted ``ABORT`` publishes ``std_msgs/Empty`` on the SMARC abort topic and
answers with a DCCL ``OK``. Targeted ``ENOUGH`` publishes the WARAPS
``signal-unit`` ``$enough`` JSON on ``waraps/tst/command`` (the same string
the MQTT bridge delivers) and answers with ``OK``. It does not publish the
abort topic. ``ENOUGH_TASK`` publishes ``signal-task`` ``$enough`` on
``waraps/exec/command`` for the task in ``waraps/sensor/executing_tasks``.
The rest of that queue stays. The service waits for that ``OK`` and sends the command again,
with a new sequence, until it arrives. ``start_telemetry`` and
``stop_telemetry`` use the same wait. When ``handle_telemetry`` is set, an
addressed telemetry command is published on ``acoustic_telemetry`` for the
beacon and answered with ``OK``.

``ABORT_ALL`` is a panic shout. Vehicles that hear it abort and stay quiet.
The sender is the control center and does not abort itself. The service
repeats the shout and returns once the frames are on the air.

This node does not configure the Teensy and does not return it to WIRE mode.
The follower or beacon already owns that, and a second ``$Y`` would kick it
off the air.
"""

import json
import random
import threading
from dataclasses import dataclass

import rclpy
from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty, String

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_interfaces.srv import AcousticCommand
from smarc_msgs.msg import Topics
from serial_ping_pkg.common.acoustic_command import (
    CONFIRM_ALL,
    REQUEST_CODES,
    CommandCode,
    CommandFrame,
    modem_int,
    pack_command,
    parse_command,
    parse_target,
    unpack_command,
)
from serial_ping_pkg.common.command_rules import SeqMemory, ack_matches, decide_on_frame
from serial_ping_pkg.common.driver_client import DriverClient
from serial_ping_pkg.common.node_clock import wait_on_node_clock
from serial_ping_pkg.common.waraps_signals import current_task_uuid, enough_task_exec_body, enough_tst_body
from serial_ping_pkg.tuper_owtt import teensy_interface as ti


@dataclass
class _PendingAck:
    """The addressed command the service is waiting on an OK for."""

    seq: int
    expect: int                   # the modem it was sent to; only its OK counts
    acked_by: int | None = None   # who acked, once someone has


# A service call blocks its thread while it waits for the OK, and the frame
# carrying that OK needs another thread to arrive on.
_EXECUTOR_THREADS = 4

# The telemetry codes. Their names are what the beacon reads on ACOUSTIC_TELEMETRY.
_TELEMETRY_CODES = (CommandCode.START_TELEMETRY, CommandCode.STOP_TELEMETRY)


class AcousticCmdNode(Node):
    """Hears acoustic commands for this modem and acts on them; sends them for the service."""

    def __init__(self) -> None:
        super().__init__('acoustic_cmd_node')
        id_desc = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('robot_name', '')
        self.declare_parameter('own_modem_id', '', id_desc)
        self.declare_parameter('allowed_senders', '')
        self.declare_parameter('handle_telemetry', False)
        self.declare_parameter('telemetry_senders', '')
        self.declare_parameter('ack_timeout_s', 3.0)
        self.declare_parameter('max_attempts', 3)
        self.declare_parameter('panic_shouts', 3)
        self.declare_parameter('panic_gap_s', 2.0)

        # The vehicle an acoustic ENOUGH signals, as the tst unit name.
        self._robot_name = self.get_parameter('robot_name').get_parameter_value().string_value
        if not self._robot_name:
            raise ValueError(
                'acoustic_cmd_node: robot_name is empty; an acoustic ENOUGH needs the unit to signal. '
                'Launch it with robot_name:=<vehicle>.')
        self._own = modem_int(self.get_parameter('own_modem_id').value)
        self._ack_timeout_s = self.get_parameter('ack_timeout_s').get_parameter_value().double_value
        self._max_attempts = max(1, self.get_parameter('max_attempts').get_parameter_value().integer_value)
        self._panic_shouts = max(1, self.get_parameter('panic_shouts').get_parameter_value().integer_value)
        self._panic_gap_s = self.get_parameter('panic_gap_s').get_parameter_value().double_value
        allow_text = self.get_parameter('allowed_senders').get_parameter_value().string_value
        self._allow = self._id_list(allow_text)
        self._handle_telemetry = self.get_parameter('handle_telemetry').get_parameter_value().bool_value
        telem_text = self.get_parameter('telemetry_senders').get_parameter_value().string_value
        self._telemetry_allow = self._id_list(telem_text)

        self._abort_pub = self.create_publisher(Empty, Topics.ABORT_TOPIC, 10)
        self._enough_pub = self.create_publisher(String, Topics.WARA_PS_TST_COMMAND_TOPIC, 10)
        self._exec_pub = self.create_publisher(String, Topics.WARA_PS_EXEC_COMMAND_TOPIC, 10)
        self._current_task_uuid: str | None = None
        self.create_subscription(
            String, Topics.WARA_PS_SENSOR_EXECUTING_TASKS_TOPIC, self._on_executing_tasks, 10)
        self._telemetry_pub = self.create_publisher(
            String, PackageTopics.ACOUSTIC_TELEMETRY_TOPIC, 10)
        self._seqs = SeqMemory()
        # Receivers drop a repeated (sender, seq) as a modem duplicate but
        # still ack it. Starting every run at 1 made the first command after a
        # restart look like a duplicate of the last run's first command: acked,
        # never acted on. A random start makes that collision 1 in 65535.
        self._seq = random.randint(0, 65534)
        self._lock = threading.Lock()
        self._ack_event = threading.Event()
        self._pending: _PendingAck | None = None

        group = ReentrantCallbackGroup()
        self.driver = DriverClient(self, on_frame=self._on_frame, callback_group=group)
        self.create_service(
            AcousticCommand, PackageTopics.ACOUSTIC_COMMAND_SERVICE, self._on_command, callback_group=group)

        if self._own is None:
            self.get_logger().error(
                'own_modem_id is not 001-255; acoustic abort will refuse to send or act.')
        else:
            allow = ', '.join(f'{n:03d}' for n in self._allow) or 'anyone'
            self.get_logger().info(
                f'Acoustic commands for modem {self._own:03d}. '
                f'Abort topic {self._abort_pub.topic_name}. '
                f'Enough topic {self._enough_pub.topic_name}. '
                f'Task enough topic {self._exec_pub.topic_name}. Senders: {allow}. '
                f'Targeted abort waits {self._ack_timeout_s:.1f}s, '
                f'{self._max_attempts} attempts. '
                f'Panic shouts {self._panic_shouts} times, {self._panic_gap_s:.1f}s apart, no ack. '
                f'Telemetry commands {"on" if self._handle_telemetry else "off"}.')

    @staticmethod
    def _id_list(text: str | None) -> list[int]:
        found = []
        cleaned = '' if text is None else str(text).replace('[', '').replace(']', '')
        for piece in cleaned.replace(';', ',').split(','):
            number = modem_int(piece)
            if number is not None:
                found.append(number)
        return found

    def _next_seq(self) -> int:
        with self._lock:
            self._seq = 1 if self._seq >= 65535 else self._seq + 1
            return self._seq

    def _send_blob(self, blob: bytes) -> None:
        self.driver.write_bytes(ti.build_broadcast_command(blob))

    def _send_ok(self, cmd: CommandFrame) -> None:
        blob = pack_command(CommandFrame(
            CommandCode.OK, dest=cmd.sender, sender=self._own, seq=cmd.seq))
        self._send_blob(blob)

    def _on_frame(self, data: bytes, stamp: Time) -> None:
        del stamp
        parsed = ti.parse_broadcast_payload(data)
        if parsed is None:
            return
        modem_id, payload = parsed
        cmd = unpack_command(payload)
        if cmd is None:
            return
        if modem_int(modem_id) != cmd.sender:
            return
        if cmd.code is CommandCode.OK:
            self._note_ok(cmd)
            return
        self._accept_from_air(cmd)

    def _accept_from_air(self, cmd: CommandFrame) -> None:
        """Act on a received command the first time (sender, seq) is heard, and ack it every time.

        Acking a repeat again is on purpose: the first OK may have been lost.
        ABORT_ALL is a shout and is never acked.
        """
        with self._lock:
            fresh = decide_on_frame(
                cmd, self._own, handle_telemetry=self._handle_telemetry, allowed_senders=self._allow,
                telemetry_senders=self._telemetry_allow, seqs=self._seqs, logger=self.get_logger())
        if fresh is None:
            return
        if fresh:
            self._act(cmd)
        if cmd.code is CommandCode.ABORT_ALL:
            return
        try:
            self._send_ok(cmd)
        except Exception as exc:
            self.get_logger().error(
                f"Failed to ack {cmd.code.name}: {exc}")

    def _act(self, cmd: CommandFrame) -> bool:
        """Do what the command asks on this vehicle. No gate and no ack.

        Returns False when there was nothing to do (enough_task with no
        running task), so a local caller can say so.
        """
        code = cmd.code
        origin = f"{code.name} from {cmd.sender:03d} seq {cmd.seq}"
        if code in (CommandCode.ABORT, CommandCode.ABORT_ALL):
            self._abort_pub.publish(Empty())
            self.get_logger().warning(f"{origin}; published {self._abort_pub.topic_name}.")
            return True
        if code is CommandCode.ENOUGH:
            body = enough_tst_body(self._robot_name)
            body['com-uuid'] = f"acoustic-enough-{cmd.sender:03d}-{cmd.seq}"
            msg = String()
            msg.data = json.dumps(body)
            self._enough_pub.publish(msg)
            self.get_logger().warning(f"{origin}; published {self._enough_pub.topic_name}.")
            return True
        if code is CommandCode.ENOUGH_TASK:
            with self._lock:
                task_uuid = self._current_task_uuid
            if not task_uuid:
                self.get_logger().warning(f"{origin}; no running task, queue left as it is.")
                return False
            body = enough_task_exec_body(task_uuid)
            body['com-uuid'] = (
                f"acoustic-enough-task-{cmd.sender:03d}-{cmd.seq}")
            msg = String()
            msg.data = json.dumps(body)
            self._exec_pub.publish(msg)
            self.get_logger().warning(f"{origin}; task {task_uuid} on {self._exec_pub.topic_name}.")
            return True
        msg = String()
        msg.data = code.name
        self._telemetry_pub.publish(msg)
        self.get_logger().info(f"{origin}; published {self._telemetry_pub.topic_name}.")
        return True

    def _on_executing_tasks(self, msg: String) -> None:
        task_uuid = current_task_uuid(msg.data)
        with self._lock:
            self._current_task_uuid = task_uuid

    def _note_ok(self, cmd: CommandFrame) -> None:
        with self._lock:
            pending = self._pending
            if pending is None or self._own is None:
                return
            if not ack_matches(cmd, cmd.sender, pending.seq, self._own, pending.expect):
                return
            pending.acked_by = cmd.sender
        self._ack_event.set()

    def _arm(self, seq: int, expect_sender: int) -> None:
        with self._lock:
            self._pending = _PendingAck(seq=seq, expect=expect_sender)
        self._ack_event.clear()

    def _on_command(self, request: AcousticCommand.Request, response: AcousticCommand.Response) -> AcousticCommand.Response:
        if self._own is None:
            response.success = False
            response.message = 'own_modem_id is not a modem id 001-255'
            return response
        code = parse_command(request.command)
        if code is None:
            response.success = False
            words = ', '.join(known.name.lower() for known in REQUEST_CODES)
            response.message = f'command must be one of {words}'
            return response
        if code is CommandCode.ABORT_ALL:
            return self._panic(response)
        dest = parse_target(request.target)
        if dest is None:
            response.success = False
            response.message = 'target must be a modem id 001-255'
            return response
        return self._addressed(code, dest, response)

    def _addressed(self, code: CommandCode, dest: int, response: AcousticCommand.Response) -> AcousticCommand.Response:
        for attempt in range(1, self._max_attempts + 1):
            seq = self._next_seq()
            cmd = CommandFrame(code, dest=dest, sender=self._own, seq=seq)
            # Addressed to this modem: nobody else acts on it, so do not
            # spend air time on it.
            if dest == self._own:
                return self._apply_locally(code, cmd, response)
            self._arm(seq, dest)
            try:
                self._send_blob(pack_command(cmd))
            except Exception as exc:
                response.success = False
                response.message = f'not sent: {exc}'
                return response
            if wait_on_node_clock(self, self._ack_event, self._ack_timeout_s):
                with self._lock:
                    who = self._pending.acked_by if self._pending else dest
                response.success = True
                response.message = (
                    f"ack from {who:03d} for {code.name} {dest:03d} "
                    f"on attempt {attempt}")
                return response
            self.get_logger().warning(
                f'No ack from {dest:03d} for seq {seq} (attempt {attempt}).')
        response.success = False
        response.message = (
            f'no ack from {dest:03d} after {self._max_attempts} attempts')
        return response

    def _apply_locally(self, code: CommandCode, cmd: CommandFrame,
                       response: AcousticCommand.Response) -> AcousticCommand.Response:
        # The operator is on this box: no sender gate, no seq memory, no ack.
        if code in _TELEMETRY_CODES and not self._handle_telemetry:
            response.success = False
            response.message = 'this modem is not handling telemetry commands'
            return response
        if not self._act(cmd):
            response.success = False
            response.message = f'{code.name}: no running task on this modem {self._own:03d}'
            return response
        response.success = True
        response.message = f'{code.name} applied on this modem {self._own:03d}'
        return response

    def _panic(self, response: AcousticCommand.Response) -> AcousticCommand.Response:
        sent = 0
        for shout in range(self._panic_shouts):
            seq = self._next_seq()
            try:
                blob = pack_command(CommandFrame(
                    CommandCode.ABORT_ALL, dest=self._own, sender=self._own,
                    seq=seq, confirm=CONFIRM_ALL))
                self._send_blob(blob)
            except Exception as exc:
                response.success = False
                response.message = f'sent {sent} of {self._panic_shouts}: {exc}'
                return response
            sent += 1
            if shout + 1 < self._panic_shouts and self._panic_gap_s > 0.0:
                # Node clock, so the shouts are spaced in the world's time.
                self.get_clock().sleep_for(Duration(seconds=self._panic_gap_s))
        response.success = True
        response.message = (
            f'shouted ABORT_ALL {sent} times from {self._own:03d}; no ack expected')
        return response


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = AcousticCmdNode()
    executor = MultiThreadedExecutor(num_threads=_EXECUTOR_THREADS)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
