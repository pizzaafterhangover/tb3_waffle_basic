"""Nav2 for the real robot: the fixed map, AMCL and the servers that a drive needs. start.bash calls this.

The lifecycle manager starts 5 s after the servers. Started together, 9 of 96 starts hung; with the pause 0 of 96 (nav_bench/startup).
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
# The folded arm is 5-10 cm from the lidar and stops the collision monitor. 12 cm around the lidar is all inside the robot body.
NAN = float('nan')
# The arm also hides 138-204 deg behind the robot. Single false points get through a slit there, and a mark that the lidar cannot see again
# is never cleared: one such mark 3 cm behind the robot refused every turn at a goal (2026-12-24, nav_bench/corner). So nothing from there counts.
SCAN_FILTER = {
    'filter1': {'name': 'rear', 'type': 'laser_filters/LaserScanAngularBoundsFilterInPlace', 'params': {'lower_angle': 2.41, 'upper_angle': 3.56}},
    'filter2': {'name': 'arm', 'type': 'laser_filters/LaserScanRangeFilter', 'params': {
        'lower_threshold': 0.12, 'upper_threshold': 3.5, 'lower_replacement_value': NAN, 'upper_replacement_value': NAN}}}
TO_SMOOTHER = [('cmd_vel', 'cmd_vel_nav')]
SERVERS = {  # name: package, remappings
    'map_server': ('nav2_map_server', []), 'amcl': ('nav2_amcl', []), 'planner_server': ('nav2_planner', []),
    'controller_server': ('nav2_controller', TO_SMOOTHER), 'bt_navigator': ('nav2_bt_navigator', []), 'behavior_server': ('nav2_behaviors', TO_SMOOTHER),
    'velocity_smoother': ('nav2_velocity_smoother', TO_SMOOTHER), 'collision_monitor': ('nav2_collision_monitor', []),
    'waypoint_follower': ('nav2_waypoint_follower', []),  # the Waypoint button of RViz
}


def start(context):
    params = [str(HERE / 'nav2.yaml'), {'use_sim_time': False}]
    extra = {'map_server': [{'yaml_filename': LaunchConfiguration('map').perform(context)}],
             'bt_navigator': [{'default_nav_to_pose_bt_xml': str(HERE / 'tree.xml')}]}
    pose = LaunchConfiguration('pose').perform(context).split()
    if pose:
        x, y, yaw = map(float, pose)
        extra['amcl'] = [{'set_initial_pose': True, 'initial_pose.x': x, 'initial_pose.y': y, 'initial_pose.yaw': yaw}]
    # controller_server has no name here: its local costmap would get the same one.
    nodes = [Node(package=package, executable=name, name=None if name == 'controller_server' else name, output='screen',
                  parameters=[*params, *extra.get(name, [])], remappings=remap) for name, (package, remap) in SERVERS.items()]
    manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_nav2', output='screen',
                   parameters=[{'autostart': True, 'use_sim_time': False, 'node_names': list(SERVERS)}])
    nodes.append(Node(package='laser_filters', executable='scan_to_scan_filter_chain', output='screen', parameters=[SCAN_FILTER]))
    return [*nodes, TimerAction(period=5.0, actions=[manager])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('map', default_value=str(HERE / 'arena_1216_final.yaml')),
                              DeclareLaunchArgument('pose', default_value='', description='"x y yaw" on the map; empty: set it in RViz'),
                              OpaqueFunction(function=start)])
