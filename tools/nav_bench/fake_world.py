"""Stand-in for Gazebo and its bridge, to test drive.py without them: same topics, perfect motion, no collisions.

Only for testing the tools. It has no wheel slip of its own and no contact forces, so never judge a setting with it.
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/lessons/19-open-rmf'))
from arena_map import wall_boxes  # noqa: E402

STEP, BEAMS = 0.01, 400  # make_bag.py builds each 10 Hz scan from ten 100 Hz scans of 400 beams


def cast(x, y, angles, boxes):
    """Distance along each ray to the nearest box (slab method)."""
    with np.errstate(divide='ignore', invalid='ignore'):
        near, far = np.zeros((len(angles), len(boxes))), np.full((len(angles), len(boxes)), np.inf)
        for origin, direction, low, high in ((x, np.cos(angles), boxes[:, 0], boxes[:, 2]), (y, np.sin(angles), boxes[:, 1], boxes[:, 3])):
            a, b = (low - origin) / direction[:, None], (high - origin) / direction[:, None]
            near, far = np.fmax(near, np.fmin(a, b)), np.fmin(far, np.fmax(a, b))
    return np.where(near <= far, near, np.inf).min(1)


def main():
    x, y, box_x, box_y, lidar_x = map(float, sys.argv[1:6])
    walls = np.array(list(wall_boxes()))
    box = np.array([[box_x - .1, box_y - .1, box_x + .1, box_y + .1]])
    state = {'v': 0.0, 'w': 0.0, 'at': 0.0, 'box': False}
    rclpy.init()
    node = rclpy.create_node('fake_world')
    clock = node.create_publisher(Clock, '/clock_raw', qos_profile_sensor_data)
    scan = node.create_publisher(LaserScan, '/scan_raw', qos_profile_sensor_data)
    truth = node.create_publisher(Odometry, '/truth_odom', 50)
    node.create_subscription(TwistStamped, '/cmd_vel_robot', lambda m: state.update(
        v=m.twist.linear.x, w=m.twist.angular.z, at=time.monotonic()), 10)
    node.create_subscription(Bool, '/box', lambda m: state.update(box=m.data), 10)
    rng, heading, tick, began = np.random.default_rng(0), 0.0, 100, time.monotonic()
    try:
        while rclpy.ok():
            tick += 1
            while (left := began + (tick - 100) * STEP - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=left)
            if time.monotonic() - state['at'] < 0.5:  # the robot stops too when commands end
                x += state['v'] * math.cos(heading) * STEP
                y += state['v'] * math.sin(heading) * STEP
                heading += state['w'] * STEP
            now = Clock()
            now.clock.sec, now.clock.nanosec = tick // 100, tick % 100 * 10**7
            clock.publish(now)
            out = LaserScan(angle_min=0.0, angle_increment=2 * math.pi / BEAMS, range_min=0.05, range_max=12.0)
            out.header.stamp = now.clock
            boxes = np.r_[walls, box] if state['box'] else walls
            out.ranges = (cast(x + lidar_x * math.cos(heading), y + lidar_x * math.sin(heading),
                               heading + np.arange(BEAMS) * 2 * math.pi / BEAMS, boxes) + rng.normal(0, 0.007, BEAMS)).tolist()
            scan.publish(out)
            if tick % 2 == 0:
                odom = Odometry()
                odom.header.stamp = now.clock
                odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
                odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
                truth.publish(odom)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
