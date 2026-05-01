"""
sim.launch.py
-------------

Starts the complete Greenswip simulation pipeline:
- Gazebo / Ignition world
- robot_state_publisher
- robot spawn from xacro
- ROS <-> Gazebo bridge
- OpenCV box detector
- Ackermann controller

Set shuffle:=true to generate a temporary world where the four shapes are
randomly assigned to the fixed ground-plane slots in shuffle_shapes.py.
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

from greenswip_ackermann.shuffle_shapes import create_shuffled_world


def _as_bool(value):
    """Accept common true/false strings from ROS launch arguments."""
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('greenswip_ackermann')

    world_name = LaunchConfiguration('world').perform(context)
    shuffle = _as_bool(LaunchConfiguration('shuffle').perform(context))
    seed_text = LaunchConfiguration('seed').perform(context).strip()

    urdf = os.path.join(pkg, 'urdf', 'ack.urdf.xacro')
    bridge_config = os.path.join(pkg, 'config', 'bridge.yaml')
    world_path = os.path.join(pkg, 'worlds', world_name)

    # If requested, write a temporary shuffled world and launch that copy. The
    # original shapes.sdf remains untouched in the package.
    if shuffle:
        seed = int(seed_text) if seed_text else int(time.time())
        shuffled_world = f'/tmp/greenswip_shapes_seed_{seed}.sdf'
        create_shuffled_world(world_path, shuffled_world, seed=seed)
        world_path = shuffled_world
        print(f'[sim.launch.py] Using shuffled world: {world_path}  seed={seed}')

    robot_description = {'robot_description': Command(['xacro ', urdf])}

    return [
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r', world_path],
            output='screen',
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[robot_description, {'use_sim_time': True}],
            output='screen',
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', 'ack_bot', '-z', '0.05'],
            output='screen',
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_config}],
            output='screen',
        ),

        Node(
            package='greenswip_ackermann',
            executable='box_detector',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),

        Node(
            package='greenswip_ackermann',
            executable='ackermann_controller',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='shapes.sdf',
            description='World file from the package worlds folder',
        ),
        DeclareLaunchArgument(
            'shuffle',
            default_value='false',
            description='Shuffle target and decoy positions before starting Gazebo',
        ),
        DeclareLaunchArgument(
            'seed',
            default_value='',
            description='Optional shuffle seed. Leave empty for a new random arrangement.',
        ),
        OpaqueFunction(function=launch_setup),
    ])
