import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'mrm1_perception'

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
    description='Integrasi kamera (ZED SDK) + YOLO untuk MRM1.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fake_camera_pub = mrm1_perception.fake_camera_pub:main',
            'fake_camera_servo = mrm1_perception.fake_camera_servo:main',
            'esp32_servo_bridge = mrm1_perception.esp32_servo_bridge:main',
            'zed2i_rgbd_publisher = mrm1_perception.zed2i_rgbd_publisher:main',
            'zed_v4l2_stereo_publisher = mrm1_perception.zed_v4l2_stereo_publisher:main',
        ],
    },
)
