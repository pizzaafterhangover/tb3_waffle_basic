#!/usr/bin/env python3
"""Stands in for bringup in Gazebo: /scan, /odom and TF like the real robot, /cmd_vel to the simulated wheels.

Everything is stamped with the wall clock, as on the robot, so Nav2 runs without use_sim_time.
"""
import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

BEAMS, SLICES = 400, 10  # one 10 Hz turn of the LiDAR is built from 10 scans of 100 Hz, so it smears while turning
# Per 10 degrees, counter-clockwise from the front, counted in recordings of the real robot:
# percent of beams without a return, and percent that hit the folded arm.
BLOCKED = [1, 2, 1, 1, 3, 1, 3, 0, 2, 0, 0, 0, 0, 0, 92, 84, 61, 86, 55, 93, 34, 3, 1, 2, 4, 6, 1, 1, 1, 6, 1, 4, 0, 3, 1, 3]
ON_ARM = {15: 10, 16: 20, 17: 13, 18: 24, 19: 7}


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def transform(parent, child, x, y, z, yaw=0.0):
    t = TransformStamped(child_frame_id=child)
    t.header.frame_id = parent
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


class FakeBringup(Node):
    def __init__(self):
        super().__init__('fake_bringup')
        self.random = np.random.default_rng(1)  # another number gives other odometry errors and blocked beams
        # As measured on the real robot: the IMU is about 1 % off, the wheels count up to 10 % too much distance.
        self.turn_scale, self.distance_scale = self.random.normal(1.0, .01), self.random.uniform(1.0, 1.1)
        sector = np.arange(BEAMS)[::-1] * 360 // BEAMS // 10
        self.blocked = self.random.random(BEAMS) * 100 < np.array(BLOCKED)[sector]
        self.on_arm = self.random.random(BEAMS) * 100 < np.array([ON_ARM.get(s, 0) for s in sector])
        self.slices, self.delays = [], deque(maxlen=50)
        self.last, self.x, self.y, self.yaw = None, 0.0, 0.0, 0.0

        self.wheels = self.create_publisher(TwistStamped, 'cmd_vel_robot', 10)
        self.scan = self.create_publisher(LaserScan, 'scan', 10)
        self.odom = self.create_publisher(Odometry, 'odom', 50)
        self.tf, self.static_tf = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        self.static_tf.sendTransform([transform('base_footprint', 'base_link', 0.0, 0.0, .010),
                                      transform('base_link', 'base_scan', -.024, 0.0, .122)])
        self.create_subscription(TwistStamped, 'cmd_vel', self.on_command, 10)
        self.create_subscription(LaserScan, 'scan_raw', self.on_slice, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'truth_odom', self.on_truth, 50)

    def on_command(self, m):  # drive.cpp sends whole steps of 0.01 m/s and 0.01 rad/s
        m.twist.linear.x, m.twist.angular.z = (math.floor(v * 100 + .5) / 100 for v in (m.twist.linear.x, m.twist.angular.z))
        self.wheels.publish(m)

    def wall(self, sim):  # smallest delay of the last second: Gazebo can fall behind, and old stamps stop the robot
        return Time(nanoseconds=int((sim + min(self.delays)) * 1e9)).to_msg()

    def on_slice(self, m):
        stamp = seconds(m.header.stamp)
        if self.slices and not .009 < stamp - self.slices[-1][0] < .011:
            self.slices = []  # a slice was lost, start the turn again
        self.slices.append((stamp, np.array(m.ranges, dtype=np.float32)[::-1]))  # the real LiDAR turns clockwise
        if len(self.slices) < SLICES or not self.delays:
            self.slices = self.slices[-SLICES:]
            return
        turn = np.stack([r for _, r in self.slices])
        ranges = turn[np.arange(BEAMS) * SLICES // BEAMS, np.arange(BEAMS)]
        ranges[~np.isfinite(ranges) | self.blocked] = 0.0
        ranges[self.on_arm] = self.random.normal(.065, .005, self.on_arm.sum())
        step = 2 * math.pi / BEAMS
        out = LaserScan(angle_min=2 * math.pi - step, angle_max=0.0, angle_increment=-step, time_increment=.1 / BEAMS,
                        scan_time=.1, range_min=.05, range_max=12.0, ranges=ranges.tolist(), intensities=[0.0] * BEAMS)
        out.header.stamp, out.header.frame_id = self.wall(self.slices[0][0]), 'base_scan'
        self.slices = []
        self.scan.publish(out)

    def on_truth(self, m):
        sim, p, q = seconds(m.header.stamp), m.pose.pose.position, m.pose.pose.orientation
        self.delays.append(time.time() - sim)
        now = sim, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        if self.last and sim > self.last[0]:
            dt = sim - self.last[0]
            turn = math.remainder(now[3] - self.last[3], math.tau) / self.turn_scale
            forward = ((now[1] - self.last[1]) * math.cos(now[3]) + (now[2] - self.last[2]) * math.sin(now[3])) * self.distance_scale
            self.x += forward * math.cos(self.yaw + turn / 2)
            self.y += forward * math.sin(self.yaw + turn / 2)
            self.yaw = math.remainder(self.yaw + turn, math.tau)
            t = transform('odom', 'base_footprint', self.x, self.y, 0.0, self.yaw)
            t.header.stamp = self.wall(sim)
            o = Odometry(header=t.header, child_frame_id='base_footprint')
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.orientation = self.x, self.y, t.transform.rotation
            o.twist.twist.linear.x, o.twist.twist.angular.z = forward / dt, turn / dt
            self.odom.publish(o)
            self.tf.sendTransform(t)
        self.last = now


if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(FakeBringup())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
