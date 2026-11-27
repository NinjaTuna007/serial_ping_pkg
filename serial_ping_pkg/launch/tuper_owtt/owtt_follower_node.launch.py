"""Launch the OWTT follower (receiver) node.

The serial link to the Teensy is owned by the succorfish_driver node (use its
"teensy" profile); launch it separately or set start_driver:=true here for a
single-node run.

The node runs in the robot_name namespace. It reads smarc/latlon and
smarc/sound_velocity there, and its outputs ``owtt/m<modem_id>/latlon`` and
``owtt/m<modem_id>/range`` land there too, e.g. ``/lolo/owtt/m067/range``.
The modem id is taken from the broadcast; it is not a launch argument.

A follower without its own sound-velocity sensor reads another robot's:
``sound_velocity_robot:=stick_3`` remaps its smarc/sound_velocity onto
/stick_3/smarc/sound_velocity.
"""
import launch
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from serial_ping_interfaces.msg import Topics as PackageTopics


def generate_launch_description():
    robot_name = LaunchConfiguration('robot_name')
    sound_velocity_robot = LaunchConfiguration('sound_velocity_robot')
    # Empty: this robot's own topic. Otherwise that robot's, absolute.
    sound_velocity_source = PythonExpression([
        "'", PackageTopics.SOUND_VELOCITY_TOPIC, "' if '", sound_velocity_robot,
        "' == '' else '/' + '", sound_velocity_robot, "' + '/",
        PackageTopics.SOUND_VELOCITY_TOPIC, "'",
    ])

    return launch.LaunchDescription([
        DeclareLaunchArgument(
            'robot_name', default_value='lolo',
            description='Vehicle name; namespace of the node and its topics'),
        DeclareLaunchArgument(
            'start_driver', default_value='false',
            description='Also launch succorfish_driver in the same namespace'),
        DeclareLaunchArgument(
            'driver_profile', default_value='teensy',
            description='Driver profile: teensy (115200/ttyACM) or succorfish (9600/ttyUSB)'),
        DeclareLaunchArgument(
            'driver_namespace', default_value=robot_name,
            description='Namespace for the driver (defaults to robot_name, matching the node)'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('succorfish_driver'),
                    'launch',
                    'succorfish_driver.launch',
                ]),
            ]),
            condition=IfCondition(LaunchConfiguration('start_driver')),
            launch_arguments={
                'profile': LaunchConfiguration('driver_profile'),
                'namespace': LaunchConfiguration('driver_namespace'),
            }.items(),
        ),

        # OWTT range conversion
        DeclareLaunchArgument('owtt_delta_prefix', default_value='#I',
                              description='Teensy OWTT delta line prefix'),
        DeclareLaunchArgument('owtt_offset_us', default_value='79500.0',
                              description='Fallback offset subtracted from delta (µs); '
                                          'overridden per-leader once auto-cal locks'),
        DeclareLaunchArgument(
            'auto_calibrate', default_value='true',
            description='Learn offset_us per leader from GPS truth (own vs broadcast)'),
        DeclareLaunchArgument(
            'calib_min_samples', default_value='5',
            description='GPS-truth samples before auto-cal locks per leader'),
        DeclareLaunchArgument(
            'calib_window', default_value='20',
            description='Max samples kept in the auto-cal running median'),
        DeclareLaunchArgument(
            'default_sound_velocity', default_value='1500.0',
            description='Sound speed (m/s) until smarc/sound_velocity publishes one'),
        DeclareLaunchArgument(
            'sound_velocity_robot', default_value='',
            description='Robot whose smarc/sound_velocity to use; empty = this one'),
        DeclareLaunchArgument('leader_gps_msg_type', default_value='GeoPoint',
                              description='GeoPoint | NavSatFix'),

        # Leaders are not listed here. The node opens owtt/m<modem_id>/...
        # the first time a broadcast from that modem arrives.
        DeclareLaunchArgument(
            'own_modem_id', default_value='101',
            description="This receiver's own modem address (for the $Y config command)"),
        DeclareLaunchArgument(
            'mode', default_value='receiver',
            description='receiver | wire (wire = passive, Teensy transparent)'),
        DeclareLaunchArgument('command_terminator', default_value='\r\n',
                              description='Terminator appended to Teensy commands'),
        DeclareLaunchArgument(
            'ignore_pps_after_s', default_value='0',
            description='Holdover experiment: seconds since Teensy boot after which it '
                        'ignores PPS and free-runs on the OCXO (0 = never; '
                        'normal sticks keep 0)'),
        Node(
            package='serial_ping_pkg',
            executable='owtt_follower_node',
            name='owtt_follower_node',
            namespace=robot_name,
            output='screen',
            remappings=[(PackageTopics.SOUND_VELOCITY_TOPIC, sound_velocity_source)],
            parameters=[{
                # Explicit str: '#I' would otherwise parse as a YAML comment
                # (None) and '001' as int 1 during launch's type inference.
                'owtt.delta_prefix': ParameterValue(
                    LaunchConfiguration('owtt_delta_prefix'), value_type=str),
                'owtt.offset_us': LaunchConfiguration('owtt_offset_us'),
                'owtt.auto_calibrate': ParameterValue(
                    LaunchConfiguration('auto_calibrate'), value_type=bool),
                'owtt.calib_min_samples': LaunchConfiguration('calib_min_samples'),
                'owtt.calib_window': LaunchConfiguration('calib_window'),
                'owtt.default_sound_velocity': LaunchConfiguration('default_sound_velocity'),
                'follower.leader_gps_msg_type': ParameterValue(
                    LaunchConfiguration('leader_gps_msg_type'), value_type=str),
                'teensy.own_modem_id': ParameterValue(
                    LaunchConfiguration('own_modem_id'), value_type=str),
                'teensy.mode': ParameterValue(
                    LaunchConfiguration('mode'), value_type=str),
                'teensy.command_terminator': ParameterValue(
                    LaunchConfiguration('command_terminator'), value_type=str),
                'teensy.ignore_pps_after_s': LaunchConfiguration('ignore_pps_after_s'),
            }],
        ),
    ])
