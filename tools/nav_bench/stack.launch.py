"""Cartographer and the Nav2 servers named in configs/ID.json, with the names and topics of nav2_bringup's navigation_launch.py.

That file has no switch to leave a server out, which is one of the experiments. With the launch option amcl,
AMCL and the fixed map take the place of Cartographer, as in real_nav2.bash.
"""
import json
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, SetParameter
from launch_ros.descriptions import ComposableNode

TO_SMOOTHER = [('cmd_vel', 'cmd_vel_nav')]
NODES = {  # name: package, executable, component, remappings
    'controller_server': ('nav2_controller', 'controller_server', 'nav2_controller::ControllerServer', TO_SMOOTHER),
    'smoother_server': ('nav2_smoother', 'smoother_server', 'nav2_smoother::SmootherServer', []),
    'planner_server': ('nav2_planner', 'planner_server', 'nav2_planner::PlannerServer', []),
    'route_server': ('nav2_route', 'route_server', 'nav2_route::RouteServer', []),
    'behavior_server': ('nav2_behaviors', 'behavior_server', 'behavior_server::BehaviorServer', TO_SMOOTHER),
    'velocity_smoother': ('nav2_velocity_smoother', 'velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', TO_SMOOTHER),
    'collision_monitor': ('nav2_collision_monitor', 'collision_monitor', 'nav2_collision_monitor::CollisionMonitor', []),
    'bt_navigator': ('nav2_bt_navigator', 'bt_navigator', 'nav2_bt_navigator::BtNavigator', []),
    'waypoint_follower': ('nav2_waypoint_follower', 'waypoint_follower', 'nav2_waypoint_follower::WaypointFollower', []),
    'docking_server': ('opennav_docking', 'opennav_docking', 'opennav_docking::DockingServer', []),
    'following_server': ('opennav_following', 'opennav_following', 'opennav_following::FollowingServer', []),
}
MANAGER = 'lifecycle_manager_nav2'


def start(context):
    config = LaunchConfiguration('config').perform(context)
    lua = Path(LaunchConfiguration('lua').perform(context)).resolve()
    options = json.loads(Path(config + '.json').read_text())['launch']
    preload = {'LD_PRELOAD': LaunchConfiguration('preload').perform(context)}  # for Cartographer only, see nodeadlock.cc
    actions = [
        Node(package='turtlebot3_manipulation_cartographer', executable='online_node', output='screen', additional_env=preload,
             parameters=[{'configuration_directory': str(lua.parent), 'configuration_basename': lua.name}]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node', output='screen', additional_env=preload,
             arguments=['-resolution', '0.05', '-publish_period_sec', str(options['grid_period'])])]
    names, params = options['servers'], config + '.yaml'
    if options.get('amcl'):
        actions = [Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                        parameters=[params, {'yaml_filename': str(Path(config).with_name('arena.map.yaml'))}]),
                   Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[params])]
    if not names:
        return actions
    extra = {'bt_navigator': [{'default_nav_to_pose_bt_xml': str(Path(config).with_name(options.get('tree', 'navigate.xml')))}],
             'route_server': [{'graph_filepath': ''}]}
    manager = [{'autostart': True, 'node_names': [*(['map_server', 'amcl'] if options.get('amcl') else []), *names]}]
    if options['composition']:
        intra = [{'use_intra_process_comms': options['intra_process']}]
        parts = [ComposableNode(package=NODES[n][0], plugin=NODES[n][2], name=n, parameters=[params, *extra.get(n, [])],
                                remappings=NODES[n][3], extra_arguments=intra) for n in names]
        parts.append(ComposableNode(package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
                                    name=MANAGER, parameters=manager, extra_arguments=intra))
        # The container needs the parameters too: the costmaps are nodes inside the servers.
        return actions + [ComposableNodeContainer(
            name='nav2_container', namespace='', package='rclcpp_components', executable='component_container', output='screen',
            parameters=[params], arguments=['--isolated', '--executor-type', 'single-threaded'], composable_node_descriptions=parts)]
    return actions + [Node(package=NODES[n][0], executable=NODES[n][1], name=None if n == 'controller_server' else n, output='screen',
                           parameters=[params, *extra.get(n, [])], remappings=NODES[n][3]) for n in names] + [
        TimerAction(period=float(LaunchConfiguration('manager_delay').perform(context) or options.get('manager_delay', 0)), actions=[
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name=MANAGER, output='screen', parameters=manager)])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('config', description='configs/ID without a suffix'),
                              DeclareLaunchArgument('lua'), DeclareLaunchArgument('preload', default_value=''),
                              DeclareLaunchArgument('manager_delay', default_value=''), DeclareLaunchArgument('sim_time', default_value='true'),
                              SetParameter('use_sim_time', LaunchConfiguration('sim_time')), OpaqueFunction(function=start)])
