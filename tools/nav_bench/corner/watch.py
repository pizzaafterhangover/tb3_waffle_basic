#!/usr/bin/env python3
"""Only listens to the real robot (domain 70). Each time RPP reports 'detected collision ahead', or a goal starts or ends, saves what the robot saw: stops/*.npz

  bash -c 'source ~/workspaces/waffle_mpx/src/tools/waffle_env.bash waffle4 && python3 watch.py'
"""
import math, time
from pathlib import Path
import numpy as np, rclpy
from nav_msgs.msg import OccupancyGrid, Path as Plan
from rcl_interfaces.msg import Log
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

OUT = Path(__file__).resolve().parent / 'stops'; OUT.mkdir(exist_ok=True)
rclpy.init(); n = rclpy.create_node('look_only_stops'); last, saved = {}, [0.0]
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
grid = lambda k: lambda m: last.__setitem__(k, m)
for k, t in (('loc', '/local_costmap/costmap'), ('glob', '/global_costmap/costmap'), ('map', '/map')): n.create_subscription(OccupancyGrid, t, grid(k), latched)
n.create_subscription(LaserScan, '/scan', grid('scan'), qos_profile_sensor_data)
n.create_subscription(Plan, '/plan', grid('plan'), 1)
b = Buffer(); TransformListener(b, n)
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def save(why):
    o = {'why': why, 't': time.time()}
    for k in ('loc', 'glob', 'map'):
        if k in last:
            m = last[k]; o[k] = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width); o[k + '_i'] = [m.info.resolution, m.info.origin.position.x, m.info.origin.position.y]
    if 'scan' in last: o['r'] = np.array(last['scan'].ranges); o['a'] = [last['scan'].angle_min, last['scan'].angle_increment, last['scan'].range_min, last['scan'].range_max]
    if 'plan' in last: o['plan'] = np.array([[p.pose.position.x, p.pose.position.y] for p in last['plan'].poses])
    for parent, child in (('map', 'base_footprint'), ('map', 'odom'), ('odom', 'base_footprint')):
        try: p = b.lookup_transform(parent, child, rclpy.time.Time()).transform; o[f'{parent}_{child}'] = [p.translation.x, p.translation.y, yaw(p.rotation)]
        except Exception as e: o[f'no_{parent}_{child}'] = str(e)
    f = OUT / (time.strftime('%H%M%S') + '.npz'); np.savez_compressed(f, **o); print(f.name, why[:90], o.get('map_base_footprint'), flush=True)


def heard(m):
    stop = 'detected collision' in m.msg
    if stop and time.time() - saved[0] < 1.5: return
    if stop or any(w in m.msg for w in ('Begin navigating', 'Goal succeeded', 'Goal failed', 'Goal canceled', 'failed to plan', 'patience', 'StopZone', '0 poses')):
        if stop: saved[0] = time.time()
        save(m.msg)


n.create_subscription(Log, '/rosout', heard, 50)
print('listening', flush=True)
try: rclpy.spin(n)
except KeyboardInterrupt: pass
