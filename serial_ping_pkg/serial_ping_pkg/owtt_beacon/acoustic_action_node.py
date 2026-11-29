"""WARA-PS actions that send one acoustic command.

Each verb is its own action server. ``waraps_officer`` lists the name in
``tasks-available`` and a ``start-task`` on that stick is the transmitter.
The goal JSON names the underwater agent. This process also publishes
vehicle-health READY, which the officer requires before it will run a task. The modem work stays in ``acoustic_cmd_node``.
"""

from smarc_msgs.msg import Topics
from std_msgs.msg import Int8

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_interfaces.srv import AcousticCommand
from serial_ping_pkg.common.acoustic_command import REQUEST_CODES, CommandCode
from serial_ping_pkg.owtt_beacon.agent_map import (
    build_agent_tables,
    resolve_acoustic_goal,
)
from serial_ping_pkg.utils import load_yaml_config


class AcousticVerb:
    """One action server, ``acoustic_<word>``, that sends one CommandCode through the service."""

    def __init__(self, node, command: CommandCode, agents_by_name, client, server_cls):
        self._node = node
        self._command = command
        # The lowercase name is both the action's suffix and the service word.
        self._word = command.name.lower()
        action_name = f'acoustic_{self._word}'
        self._agents = agents_by_name
        self._client = client
        self._target = ''
        self._future = None
        self._sent = False
        self._server = server_cls(
            node,
            action_name,
            self._on_goal,
            self._on_cancel,
            self._prepare,
            self._loop,
            self._feedback,
            loop_frequency=2.0,
        )

    def _on_goal(self, goal):
        ok, target, error = resolve_acoustic_goal(self._command, goal, self._agents)
        if not ok:
            self._node.get_logger().error(error)
            return False
        self._target = target
        return True

    def _on_cancel(self):
        self._future = None
        self._sent = False
        return True

    def _prepare(self):
        self._future = None
        self._sent = False

    def _loop(self):
        if not self._sent:
            if not self._client.service_is_ready():
                return None
            request = AcousticCommand.Request()
            request.command = self._word
            request.target = self._target
            self._future = self._client.call_async(request)
            self._sent = True
            return None
        if self._future is None or not self._future.done():
            return None
        response = self._future.result()
        if response is None:
            return False
        self._node.get_logger().info(response.message)
        return bool(response.success)

    def _feedback(self):
        if not self._sent:
            return f'waiting for acoustic_command ({self._word})'
        if self._future is not None and not self._future.done():
            return f'{self._word} in flight, target {self._target or "all"}'
        return self._word


def main(args=None):
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node

    try:
        from smarc_action_base.gentler_action_server import GentlerActionServer
    except ImportError as exc:
        raise SystemExit(
            'acoustic_action_node needs smarc_action_base (GentlerActionServer) '
            f'from the smarc2 workspace: {exc}') from exc

    rclpy.init(args=args)
    node = Node('acoustic_action_node')
    id_desc = ParameterDescriptor(dynamic_typing=True)
    config = load_yaml_config('serial_ping_pkg', 'owtt_beacon/owtt_beacon_config.yaml')
    beacon_cfg = config.get('beacon', {})
    node.declare_parameter('beacon.name', beacon_cfg.get('name', 'lolo'))
    node.declare_parameter('beacon.modem_id', beacon_cfg.get('modem_id', ''), id_desc)

    beacon_name = node.get_parameter('beacon.name').get_parameter_value().string_value
    beacon_modem = node.get_parameter('beacon.modem_id').value
    agents_by_name, _by_modem = build_agent_tables(config, beacon_name, beacon_modem)

    health_pub = node.create_publisher(Int8, Topics.VEHICLE_HEALTH_TOPIC, 10)

    def _pulse_health():
        msg = Int8()
        msg.data = Topics.VEHICLE_HEALTH_READY
        health_pub.publish(msg)

    node.create_timer(1.0, _pulse_health)
    _pulse_health()

    group = ReentrantCallbackGroup()
    client = node.create_client(
        AcousticCommand, PackageTopics.ACOUSTIC_COMMAND_SERVICE, callback_group=group)
    verbs = [
        AcousticVerb(node, command, agents_by_name, client, GentlerActionServer)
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
