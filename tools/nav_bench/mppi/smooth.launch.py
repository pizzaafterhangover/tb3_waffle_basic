import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# The folded arm shows up 5-10 cm from the LiDAR. Everything within 12 cm is inside the robot's
# own outline, so dropping it loses no real obstacle. 3.5 m matches what the tests used.
# 138-204 degrees is behind the arm: a beam that slips through it leaves a false point there which
# the LiDAR can never clear, and every turn is refused (waypoint 4 on 2026-12-24). The range filter
# comes second and turns what the first one removed into NaN.
NAN = float('nan')
SCAN_FILTER = {'filter1': {
    'name': 'rear', 'type': 'laser_filters/LaserScanAngularBoundsFilterInPlace',
    'params': {'lower_angle': 2.41, 'upper_angle': 3.56}}, 'filter2': {
    'name': 'range', 'type': 'laser_filters/LaserScanRangeFilter',
    'params': {'lower_threshold': 0.12, 'upper_threshold': 3.5,
               'lower_replacement_value': NAN, 'upper_replacement_value': NAN}}}


def generate_launch_description():
    share = get_package_share_directory('tb3_nav2')
    params = os.path.join(share, 'config', 'nav2.yaml')

    # Separate processes on purpose. One shared container is a bit lighter, but it
    # crashes on Ctrl+C and gets killed, which can break shared memory for other ROS nodes.
    def node(package, name, extra=None, remappings=None):
        return Node(
            package=package, executable=name, name=name, output='screen',
            parameters=[params, extra or {}], remappings=remappings or [])

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=os.path.join(share, 'map', 'my_map2.yaml'),
            description='Map to drive on (absolute path to the .yaml)'),

        # /scan -> /scan_filtered, which every Nav2 node reads.
        Node(package='laser_filters', executable='scan_to_scan_filter_chain',
             output='screen', parameters=[SCAN_FILTER]),

        node('nav2_map_server', 'map_server', {'yaml_filename': LaunchConfiguration('map')}),
        node('nav2_amcl', 'amcl'),
        node('nav2_planner', 'planner_server'),
        node('nav2_smoother', 'smoother_server'),

        # controller_server -> velocity_smoother -> collision_monitor -> /cmd_vel
        node('nav2_controller', 'controller_server', remappings=[('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_velocity_smoother', 'velocity_smoother',
             remappings=[('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_collision_monitor', 'collision_monitor'),
        # Spin / back up / wait for Nav2's own trees (RViz "Nav Through Poses"); our navigate.xml does not use it.
        # Its commands go through the smoother and the collision monitor like the controller's.
        node('nav2_behaviors', 'behavior_server', remappings=[('cmd_vel', 'cmd_vel_nav')]),

        node('nav2_bt_navigator', 'bt_navigator',
             {'default_nav_to_pose_bt_xml': os.path.join(share, 'config', 'navigate.xml')}),
        # RViz "Waypoint Following" sends its goals here; it drives them one by one through bt_navigator.
        node('nav2_waypoint_follower', 'waypoint_follower'),

        # Starts the others in this order and stops them in reverse. Started together with the
        # servers, 9 of 96 starts hung; 5 s later, 0 of 96 (waffle_mpx nav_bench/startup).
        # Named lifecycle_manager_nav2: the RViz Nav2 panel asks that name for its status and buttons.
        TimerAction(period=5.0, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_nav2', output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['map_server', 'amcl', 'controller_server', 'planner_server',
                               'smoother_server', 'velocity_smoother', 'collision_monitor', 'behavior_server',
                               'bt_navigator', 'waypoint_follower']}])]),
    ])
