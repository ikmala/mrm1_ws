from glob import glob
from setuptools import find_packages, setup

package_name = 'mrm1_semantic_mapping'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ikmala',
    maintainer_email='tasukseskuu@gmail.com',
    description='Workstation semantic 3D mapping for MRM1.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'semantic_graph = mrm1_semantic_mapping.semantic_graph:main',
            'rgbd_zenoh_receiver = mrm1_semantic_mapping.rgbd_zenoh_receiver:main',
            'ply_pointcloud_publisher = mrm1_semantic_mapping.ply_pointcloud_publisher:main',
            'sam_gng_target_trial = mrm1_semantic_mapping.sam_gng_target_trial:main',
            'melon_leaf_detector = mrm1_semantic_mapping.melon_leaf_detector:main',
            'rgbd_snapshot = mrm1_semantic_mapping.rgbd_snapshot:main',
            'plant_scan = mrm1_semantic_mapping.rgbd_snapshot:main_plant_scan',
            'semantic_plant_map = mrm1_semantic_mapping.semantic_plant_map:main',
            'plant_density_offline = mrm1_semantic_mapping.plant_density_offline:main',
        ],
    },
)
