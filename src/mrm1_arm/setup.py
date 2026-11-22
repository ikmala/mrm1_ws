import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'mrm1_arm'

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
    description='Node & launch khusus arm MRM1.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_bridge = mrm1_arm.arm_bridge:main',
            'arm_sim_bridge = mrm1_arm.arm_sim_bridge:main',
            'joint_state_stamper = mrm1_arm.joint_state_stamper:main',
            'arm_teleop = mrm1_arm.arm_teleop:main',
            'arm_joy_teleop = mrm1_arm.arm_joy_teleop:main',
            'arm_tcp_client = mrm1_arm.arm_tcp_client:main',
            'arm_ik_node = mrm1_arm.arm_ik_node:main',
            'arm_fk_verifier = mrm1_arm.arm_fk_verifier:main',
            'remote_joint_state_merger = mrm1_arm.remote_joint_state_merger:main',
            'camera_target = mrm1_arm.camera_target:main',
            'soil_target = mrm1_arm.soil_target:main',
            'arm_plant_mission = mrm1_arm.arm_plant_mission:main',
        ],
    },
)
