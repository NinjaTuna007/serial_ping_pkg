from setuptools import setup
import os

package_name = 'serial_ping_pkg'


def collect_data_files(src_dir, dest_prefix):
    """Install every file under src_dir, preserving its sub-directory layout.

    Lets configs/launches be grouped per sub-package (e.g. config/tuper_owtt/)
    while still landing under share/<pkg>/<dest_prefix>/<subdir>/.
    """
    entries = []
    for root, _, files in os.walk(src_dir):
        files = [f for f in files if not f.endswith('.pyc')]
        if not files:
            continue
        rel = os.path.relpath(root, src_dir)
        dest = dest_prefix if rel == '.' else os.path.join(dest_prefix, rel)
        entries.append((dest, [os.path.join(root, f) for f in files]))
    return entries


setup(
    name=package_name,
    version='0.0.0',
    packages=[
        package_name,
        package_name + '.common',
        package_name + '.acoustic_relay',
        package_name + '.tuper_owtt',
        package_name + '.owtt_beacon',
    ],
    data_files=[
        ('share/ament_index/resource_index/packages',
        ['resource/serial_ping_pkg']),
        ('share/' + package_name, ['package.xml']),
        *collect_data_files('config', 'share/' + package_name + '/config'),
        *collect_data_files('launch', 'share/' + package_name + '/launch'),
        *collect_data_files('proto', 'share/' + package_name + '/proto'),
    ],
    install_requires=['setuptools', 'pyyaml', 'numpy', 'scipy', 'paho-mqtt', 'geographiclib'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Shekhar Devm Upadhyay',
    maintainer_email='sdup@kth.se',
    description='One-way travel time ranging, beacon telemetry, acoustic commands and position relay over Succorfish NM3 modems.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'smarc_pos_broadcast_node = serial_ping_pkg.acoustic_relay.smarc_pos_broadcast_node:main',
            'smarc_pos_receiver_node = serial_ping_pkg.acoustic_relay.smarc_pos_receiver_node:main',
            'owtt_follower_node = serial_ping_pkg.tuper_owtt.owtt_follower_node:main',
            'owtt_leader_node = serial_ping_pkg.tuper_owtt.owtt_leader_node:main',
            'teensy_cmd = serial_ping_pkg.tuper_owtt.teensy_cmd:main',
            'owtt_beacon_node = serial_ping_pkg.owtt_beacon.beacon_node:main',
            'owtt_surface_unit_node = serial_ping_pkg.owtt_beacon.surface_unit_node:main',
            'owtt_inference_node = serial_ping_pkg.owtt_beacon.inference_node:main',
            'owtt_fake_mqtt = serial_ping_pkg.owtt_beacon.fake_mqtt_publisher:main',
            'acoustic_cmd_node = serial_ping_pkg.common.acoustic_cmd_node:main',
            'acoustic_action_node = serial_ping_pkg.owtt_beacon.acoustic_action_node:main',
            'owtt_vehicle_relay = serial_ping_pkg.owtt_beacon.vehicle_relay_node:main',
        ],
    },
)
