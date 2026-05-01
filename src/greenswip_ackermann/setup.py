import os
from glob import glob

from setuptools import setup

package_name = 'greenswip_ackermann'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aditi',
    maintainer_email='aditi@example.com',
    description='Minimal Ackermann vision-control pipeline for Gazebo Sim.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'box_detector = greenswip_ackermann.box_detector_node:main',
            'ackermann_controller = greenswip_ackermann.ackermann_controller_node:main',
            'shuffle_shapes = greenswip_ackermann.shuffle_shapes:main',
        ],
    },
)
