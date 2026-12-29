import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    # The simulated robot uses the same topics as the real one: on a shared network Nav2 would drive the real robot.
    if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or os.environ.get('ROS_STATIC_PEERS'):
        raise RuntimeError('Run in this terminal first: '
                           'export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=80; unset ROS_STATIC_PEERS')

    models = os.path.dirname(get_package_share_directory('nav2_minimal_tb3_sim'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', description='Open the Gazebo window'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models),
        SetEnvironmentVariable('GZ_PARTITION', f'tb3_sim_{os.environ.get("ROS_DOMAIN_ID", 0)}'),

        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', os.path.join(HERE, 'world.sdf')],
                       output='screen'),
        ExecuteProcess(cmd=['gz', 'sim', '-g'], condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(HERE, 'bridge.yaml')}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'default', '-name', 'waffle', '-file', os.path.join(HERE, 'robot.sdf'), '-z', '0.01']),
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'fake_bringup.py')], output='screen'),
    ])
