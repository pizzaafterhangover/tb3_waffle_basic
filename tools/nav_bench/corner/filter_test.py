#!/usr/bin/env python3
"""Self-check of the rear filter: sends one made-up scan through laser_filters exactly as nav2.launch.py starts it and prints which angles are gone. Own domain, this PC only."""
import math, os, subprocess, sys, time
os.environ.update(ROS_DOMAIN_ID='91', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'); os.environ.pop('ROS_STATIC_PEERS', None)
import numpy as np, rclpy, yaml
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import LaserScan
rear = {'name': 'rear', 'type': 'laser_filters/LaserScanAngularBoundsFilterInPlace', 'params': {'lower_angle': 2.41, 'upper_angle': 3.56, **eval(sys.argv[1] if len(sys.argv) > 1 else '{}')}}
arm = {'name': 'arm', 'type': 'laser_filters/LaserScanRangeFilter', 'params': {'lower_threshold': .12, 'upper_threshold': 3.5, 'lower_replacement_value': float('nan'), 'upper_replacement_value': float('nan')}}
f = os.path.join(os.environ.get('LAB_TMP', '/tmp'), 'filter.yaml'); open(f, 'w').write(yaml.safe_dump({'/**': {'ros__parameters': {'filter1': rear, 'filter2': arm}}}))
p = subprocess.Popen(['/opt/ros/lyrical/lib/laser_filters/scan_to_scan_filter_chain', '--ros-args', '--params-file', f]); rclpy.init(); n = rclpy.create_node('filter_test'); got = []
pub = n.create_publisher(LaserScan, '/scan', Q); n.create_subscription(LaserScan, '/scan_filtered', got.append, Q); t = time.time()
r = np.full(400, 1.0); r[:3] = .05; r[200] = .21
while not got and time.time() - t < 15:
    m = LaserScan(angle_min=0.0, angle_increment=2 * math.pi / 400, range_min=.05, range_max=12.0, ranges=r.tolist()); m.header.frame_id = 'base_scan'; m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); rclpy.spin_once(n, timeout_sec=.1)
p.send_signal(2); p.wait(5); assert got, 'no answer from the filter'
v = np.array(got[0].ranges); gone = np.where(~np.isfinite(v) | (v > 3.5))[0] * .9
print('gone: %d beams,' % len(gone), 'from %.0f to %.0f deg' % (gone[gone > 5].min(), gone.max()) if (gone > 5).any() else 'rear NOT removed', '| values', set(np.round(v[(gone / .9).round().astype(int)], 2).astype(str)))
assert (gone > 5).any() and abs(gone[gone > 5].min() - 138) < 1.5 and abs(gone.max() - 204) < 1.5, 'rear filter does not work'
print('ok')
