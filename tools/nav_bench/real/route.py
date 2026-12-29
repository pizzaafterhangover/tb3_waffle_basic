#!/usr/bin/env python3
"""RViz에서 마우스로 찍은 점을 테스트 경로로 저장합니다. 로봇과 다른 도메인이라 찍어도 로봇은 움직이지 않습니다.

  python3 route.py [지도.yaml] [경로.yaml]     기본: ~/maps/arena_real_1.yaml, 이 폴더의 my_route.yaml

  2D Goal Pose    누르고 끌면 점과 방향이 추가됩니다
  Publish Point   누른 곳에서 가장 가까운 점을 지웁니다
찍을 때마다 저장됩니다. RViz를 닫으면 끝납니다. 다시 켜면 저장된 점에서 이어집니다.
"""
import math
import os
import subprocess
import sys
from pathlib import Path

os.environ.update(ROS_DOMAIN_ID='96', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
os.environ.pop('ROS_STATIC_PEERS', None)
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.ndimage import distance_transform_edt
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

HERE = Path(__file__).resolve().parent
NO_PATH, TURN = 0.225, 0.31  # m from a wall: the planner refuses less; turning round needs 0.274 plus about 3 cm of lidar noise
RED, ORANGE, GREEN = (0.85, 0.1, 0.1), (0.95, 0.55, 0.0), (0.0, 0.55, 0.2)


def main():
    map_file = Path(sys.argv[1] if len(sys.argv) > 1 else '~/maps/arena_real_1.yaml').expanduser()
    route_file = Path(sys.argv[2] if len(sys.argv) > 2 else HERE / 'my_route.yaml')
    info = yaml.safe_load(map_file.read_text())
    res, (ox, oy, _) = info['resolution'], info['origin']
    image = np.flipud(np.array(Image.open(map_file.parent / info['image']).convert('L'))) / 255
    occupied, free = 1 - image > info['occupied_thresh'], 1 - image < info['free_thresh']
    wall = distance_transform_edt(~occupied) * res
    points = yaml.safe_load(route_file.read_text())['goals'] if route_file.exists() else []

    rclpy.init()
    node = rclpy.create_node('route_editor')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    map_pub, mark_pub = node.create_publisher(OccupancyGrid, '/map', latched), node.create_publisher(MarkerArray, '/route', latched)

    def clearance(x, y):
        row, col = int((y - oy) / res), int((x - ox) / res)
        return float(wall[row, col]) if 0 <= row < wall.shape[0] and 0 <= col < wall.shape[1] and free[row, col] else 0.0

    def mark(ns, i, kind, color, scale, alpha=1.0, z=0.05):
        m = Marker(ns=ns, id=i, type=kind)
        m.header.frame_id = 'map'
        m.color.r, m.color.g, m.color.b, m.color.a = *color, alpha
        m.scale.x, m.scale.y, m.scale.z = scale
        m.pose.position.z, m.pose.orientation.w = z, 1.0
        return m

    def draw():
        marks = [Marker(action=Marker.DELETEALL)]
        for i, (x, y, yaw) in enumerate(points):
            gap = clearance(x, y)
            color = RED if gap < NO_PATH else ORANGE if gap < TURN else GREEN
            circle, arrow = mark('turn', i, Marker.CYLINDER, color, (0.548, 0.548, 0.01), 0.25), mark('goal', i, Marker.ARROW, color, (0.25, 0.05, 0.05))
            text = mark('number', i, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.0), (0.0, 0.0, 0.14), z=0.2)
            for m in (circle, arrow, text):
                m.pose.position.x, m.pose.position.y = float(x), float(y)
            arrow.pose.orientation.z, arrow.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            text.text, text.pose.position.y = f'{i + 1}\n{100 * gap:.0f}cm', y + 0.16  # RViz draws a space far too wide
            marks += [circle, arrow, text]
        if len(points) > 1:
            line = mark('order', 0, Marker.LINE_STRIP, (0.1, 0.35, 0.8), (0.015, 0.0, 0.0), 0.7)
            line.points = [Point(x=float(x), y=float(y), z=0.02) for x, y, _ in points]
            marks.append(line)
        mark_pub.publish(MarkerArray(markers=marks))

    def save():
        new = route_file.with_suffix('.new')
        rows = ''.join(f'- [{x:.3f}, {y:.3f}, {yaw:.3f}]\n' for x, y, yaw in points)
        new.write_text(f'# x(m), y(m), 방향(rad). route.py로 찍은 경로\nmap: {map_file.name}\ngoals:{" []" if not points else ""}\n{rows}')
        new.replace(route_file)
        draw()

    def add(msg):
        p, q = msg.pose.position, msg.pose.orientation
        points.append([p.x, p.y, 2 * math.atan2(q.z, q.w)])
        points[-1][2] = math.remainder(points[-1][2], math.tau)
        print(f'{len(points)}번 추가: x {p.x:.2f}  y {p.y:.2f}  벽까지 {100 * clearance(p.x, p.y):.0f}cm', flush=True)
        save()

    def remove(msg):
        if points:
            i = min(range(len(points)), key=lambda k: math.hypot(points[k][0] - msg.point.x, points[k][1] - msg.point.y))
            print(f'{i + 1}번 지움', flush=True)
            del points[i]
            save()

    node.create_subscription(PoseStamped, '/goal_pose', add, 10)
    node.create_subscription(PointStamped, '/clicked_point', remove, 10)
    tf = TransformStamped(child_frame_id='route')
    tf.header.frame_id, tf.transform.rotation.w = 'map', 1.0
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(tf)
    grid = OccupancyGrid()
    grid.header.frame_id, grid.info.resolution = 'map', res
    grid.info.height, grid.info.width = image.shape
    grid.info.origin.position.x, grid.info.origin.position.y, grid.info.origin.orientation.w = float(ox), float(oy), 1.0
    grid.data = np.where(occupied, 100, np.where(free, 0, -1)).astype(np.int8).ravel().tolist()
    map_pub.publish(grid)
    draw()
    print(f'저장 위치: {route_file}  (지금 {len(points)}개)', flush=True)
    rviz = subprocess.Popen(['rviz2', '-d', str(HERE / 'route.rviz')], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        while rviz.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        rviz.terminate()
    print(f'끝: 점 {len(points)}개를 {route_file}에 저장했습니다.', flush=True)


if __name__ == '__main__':
    main()
