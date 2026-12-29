import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('tb3_cartographer'), 'config')
    # See src/absl_deadlock_off.cpp for why.
    deadlock_off = {'LD_PRELOAD': os.path.join(
        get_package_prefix('tb3_cartographer'),
        'lib', 'tb3_cartographer', 'libabsl_deadlock_off.so')}

    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the Gazebo clock instead of wall time'),

        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            output='screen',
            additional_env=deadlock_off,
            arguments=[
                '-configuration_directory', config_dir,
                '-configuration_basename', 'cartographer.lua'],
            parameters=[{'use_sim_time': use_sim_time}]),

        # Turns Cartographer's submaps into /map.
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            output='screen',
            additional_env=deadlock_off,
            arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
            parameters=[{'use_sim_time': use_sim_time}]),
    ])
