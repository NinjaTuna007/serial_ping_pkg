"""WARA-PS actions that send one acoustic command.

Each verb is its own action server. ``waraps_officer`` lists the name in
``tasks-available`` and a ``start-task`` on that stick is the transmitter.
The goal JSON names the underwater agent. This process also publishes
vehicle health, which the officer requires to read READY before it will run a
task: READY while the ``acoustic_command`` service is up, WAITING while it is
not. The modem work stays in ``acoustic_cmd_node``.

A command cannot be recalled once it is on the air, so a cancel is refused
from then on and the action ends with the service's answer. An action also
fails, instead of waiting forever, when the service does not come up or does
not answer in time.
"""

import threading
import time

from rclpy.client import Client
from rclpy.node import Node
from rclpy.task import Future
from smarc_msgs.msg import Topics
from std_msgs.msg import Int8

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_interfaces.srv import AcousticCommand
from serial_ping_pkg.common.acoustic_command import REQUEST_CODES, CommandCode
from serial_ping_pkg.common.node_clock import node_seconds
from serial_ping_pkg.owtt_beacon.agent_map import (
    DEFAULT_BEACON_MODEM_ID,
    DEFAULT_BEACON_NAME,
    Agent,
    build_agent_tables,
    resolve_acoustic_goal,
)
from serial_ping_pkg.utils import load_yaml_config

# How often each action polls its service call for the answer.
_ACTION_LOOP_HZ = 2.0
# waraps_officer runs a task only while vehicle health reads READY; this
# process says once a second whether the service that does the work is up.
_HEALTH_PERIOD_S = 1.0
# Default of action.service_wait_s: how long a goal waits for acoustic_cmd_node's
# service to appear (laptop time: it waits for a process on the graph, not for the world).
_SERVICE_WAIT_S = 10.0
# Default of action.answer_wait_s: how long a sent command waits for the
# service's answer (node clock: the service times its acks on it).
# acoustic_cmd_node's own retries end well inside this (3 attempts of 3 s, or
# 3 panic shouts 2 s apart, by default), so only a hung or dead service reaches it.
_ANSWER_WAIT_S = 60.0


class AcousticVerb:
    """One action server, ``acoustic_<word>``, that sends one CommandCode through the service."""

    def __init__(
        self,
        node: Node,
        command: CommandCode,
        agents_by_name: dict[str, Agent],
        client: Client,
        server_cls: type,
        service_wait_s: float,
        answer_wait_s: float,
    ) -> None:
        """Serve ``acoustic_<word>`` on ``node`` with ``server_cls`` (smarc's GentlerActionServer).

        A goal fails when the service is not up within ``service_wait_s``
        (laptop time) or has not answered ``answer_wait_s`` (node clock) after sending.
        """
        self._service_wait_s = service_wait_s
        self._answer_wait_s = answer_wait_s
        self._node = node
        self._command = command
        # The lowercase name is both the action's suffix and the service word.
        self._word = command.name.lower()
        action_name = f'acoustic_{self._word}'
        self._agents = agents_by_name
        self._client = client
        self._target = ''
        self._future: Future | None = None
        # The action thread sends while a cancel arrives on another; the lock
        # makes "sent" and "cancelled" exclusive, so a cancelled goal never transmits.
        self._lock = threading.Lock()
        self._sent = False
        self._cancelled = False
        self._waiting_since = 0.0   # s, time.monotonic(), when the goal began waiting for the service
        self._sent_at = 0.0         # s, node clock, when the command was handed to the service
        self._server = server_cls(
            node,
            action_name,
            self._on_goal,
            self._on_cancel,
            self._prepare,
            self._loop,
            self._feedback,
            loop_frequency=_ACTION_LOOP_HZ,
        )

    def _on_goal(self, goal: object) -> bool:
        try:
            self._target = resolve_acoustic_goal(self._command, goal, self._agents)
        except ValueError as e:
            self._node.get_logger().error(str(e))
            return False
        return True

    def _on_cancel(self) -> bool:
        """Accept a cancel only while the command has not gone to the service yet."""
        with self._lock:
            if self._sent:
                self._node.get_logger().warning(
                    f'Cannot cancel {self._word}: it is already on the air and cannot be recalled; '
                    'the action ends with the service\'s answer.')
                return False
            self._cancelled = True
            return True

    def _prepare(self) -> None:
        with self._lock:
            self._future = None
            self._sent = False
            self._cancelled = False
            self._waiting_since = time.monotonic()

    def _loop(self) -> bool | None:
        """Send once, then None until the service answers; its success ends the action.

        False when the service does not appear within ``service_wait_s`` or
        does not answer within ``answer_wait_s``.
        """
        with self._lock:
            if self._cancelled:
                # GentlerActionServer ends the goal as cancelled at its next check.
                return None
            if not self._sent:
                if not self._client.service_is_ready():
                    if time.monotonic() - self._waiting_since > self._service_wait_s:
                        self._node.get_logger().error(
                            f'{self._word}: acoustic_command service not up after {self._service_wait_s:.0f} s; not sent.')
                        return False
                    return None
                request = AcousticCommand.Request()
                request.command = self._word
                request.target = self._target
                self._future = self._client.call_async(request)
                self._sent = True
                self._sent_at = node_seconds(self._node)
                return None
        if self._future is None or not self._future.done():
            if node_seconds(self._node) - self._sent_at > self._answer_wait_s:
                self._node.get_logger().error(
                    f'{self._word}: no answer from acoustic_command after {self._answer_wait_s:.0f} s; '
                    'whether it went out is unknown.')
                return False
            return None
        response = self._future.result()
        if response is None:
            return False
        self._node.get_logger().info(response.message)
        return bool(response.success)

    def _feedback(self) -> str:
        if not self._sent:
            return f'waiting for acoustic_command ({self._word})'
        if self._future is not None and not self._future.done():
            return f'{self._word} in flight, target {self._target or "all"}'
        return self._word


def main(args: list[str] | None = None) -> None:
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor

    try:
        from smarc_action_base.gentler_action_server import GentlerActionServer
    except ImportError as exc:
        raise SystemExit(
            'acoustic_action_node needs smarc_action_base (GentlerActionServer) '
            f'from the smarc2 workspace: {exc}') from exc

    rclpy.init(args=args)
    node = Node('acoustic_action_node')
    beacon_name = node.declare_parameter('beacon.name', DEFAULT_BEACON_NAME).get_parameter_value().string_value
    # Modem ids tolerate ros2 launch coercion (str '069', int 69): dynamically typed, normalised on read.
    id_desc = ParameterDescriptor(dynamic_typing=True)
    beacon_modem = node.declare_parameter('beacon.modem_id', DEFAULT_BEACON_MODEM_ID, id_desc).value
    # The agent table is shared data, not this node's parameters: it stays in the stack's yaml.
    config = load_yaml_config('serial_ping_pkg', 'owtt_beacon/owtt_beacon_config.yaml')
    agents_by_name, _by_modem = build_agent_tables(config, beacon_name, beacon_modem)
    service_wait_s = node.declare_parameter('action.service_wait_s', _SERVICE_WAIT_S).get_parameter_value().double_value
    answer_wait_s = node.declare_parameter('action.answer_wait_s', _ANSWER_WAIT_S).get_parameter_value().double_value

    group = ReentrantCallbackGroup()
    client = node.create_client(
        AcousticCommand, PackageTopics.ACOUSTIC_COMMAND_SERVICE, callback_group=group)
    health_pub = node.create_publisher(Int8, Topics.VEHICLE_HEALTH_TOPIC, 10)

    def _pulse_health() -> None:
        msg = Int8()
        # The tasks here only work through acoustic_cmd_node: READY means it is there.
        msg.data = Topics.VEHICLE_HEALTH_READY if client.service_is_ready() else Topics.VEHICLE_HEALTH_WAITING
        health_pub.publish(msg)

    node.create_timer(_HEALTH_PERIOD_S, _pulse_health)
    _pulse_health()
    verbs = [
        AcousticVerb(
            node,
            command,
            agents_by_name,
            client,
            GentlerActionServer,
            service_wait_s=service_wait_s,
            answer_wait_s=answer_wait_s,
        )
        for command in REQUEST_CODES
    ]
    del verbs
    names = ', '.join(agent.name for agent in agents_by_name.values()) or 'none'
    node.get_logger().info(
        f'Acoustic actions up for {names}. Health on {health_pub.topic_name}. '
        f'Service {PackageTopics.ACOUSTIC_COMMAND_SERVICE}.')

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
