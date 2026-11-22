import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'mrm1_mobile'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ikmala',
    maintainer_email='tasukseskuu@gmail.com',
    description='Node & launch khusus mobile base MRM1.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_bridge_node = mrm1_mobile.odom_bridge_node:main',
            'fake_motor_plant = mrm1_mobile.fake_motor_plant:main',
            'fake_scan_pub = mrm1_mobile.fake_scan_pub:main',
            'mega_mdds10_bridge = mrm1_mobile.mega_mdds10_bridge:main',
            'telemetry_tcp_sender = mrm1_mobile.telemetry_tcp:sender_main',
            'telemetry_tcp_receiver = mrm1_mobile.telemetry_tcp:receiver_main',
            'remote_odom_tf_broadcaster = mrm1_mobile.telemetry_tcp:odom_tf_main',
            'teleop_tcp_client = mrm1_mobile.teleop_tcp_client:main',
            'domain_relay = mrm1_mobile.domain_relay:main',
            'nav_cmd_guard = mrm1_mobile.nav_cmd_guard:main',
            'cmd_relay = mrm1_mobile.cmd_relay:main',
            'state_relay = mrm1_mobile.state_relay:main',
            'cancel_relay = mrm1_mobile.cancel_relay:main',
            'nav_session = mrm1_mobile.nav_session:main',
            'jetson_capture = mrm1_mobile.jetson_capture:main',
            'scan_pose_recorder = mrm1_mobile.scan_pose_recorder:main',
            'pose_capture_eval = mrm1_mobile.pose_capture:main',
        ],
    },
)
