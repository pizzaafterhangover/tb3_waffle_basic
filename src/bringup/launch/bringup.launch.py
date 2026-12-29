import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory('bringup'),
        'urdf', 'URDF', 'turtlebot3_waffle_pi.urdf')
    with open(urdf_path) as f:
        # The ROBOTIS URDF prefixes every link with ${namespace}; empty gives plain frame names.
        robot_description = f.read().replace('${namespace}', '')

    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the Gazebo clock instead of wall time'),
        DeclareLaunchArgument(
            'lidar_port',
            # by-id path: stays the same when the USB cable is replugged.
            default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0',
            description='Serial port of the COIN D4 LiDAR'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }]),

        Node(
            package='bringup',
            executable='drive',
            output='screen',
            # Ctrl+C: the arm folds before the node exits (a few seconds); the default 5 s could cut it off.
            sigterm_timeout='15',
            parameters=[{'use_sim_time': use_sim_time}]),

        # COIN D4 (LDS-03) LiDAR -> /scan
        Node(
            package='coin_d4_driver',
            executable='single_coin_d4_node',
            output='screen',
            parameters=[
                os.path.join(
                    get_package_share_directory('coin_d4_driver'),
                    'params', 'single_lidar_node.yaml'),
                {'port': LaunchConfiguration('lidar_port')}]),
        # teleop is not started here: launch gives nodes no keyboard, run it with `ros2 run`.
    ])
