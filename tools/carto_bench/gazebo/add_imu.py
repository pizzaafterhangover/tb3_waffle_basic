"""Copy a make_bag.py recording and add the /imu a robot would publish, computed from /ground_truth.

usage: add_imu.py IN_BAG OUT_BAG
shortcut: only yaw rate and gravity, no driving acceleration or vibration; replace by a real bag with /imu when there is one.
"""
import math
import sys

import numpy as np
import rosbag2_py
from geometry_msgs.msg import PoseStamped
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu

NOISE, BIAS = 0.003, 0.001  # rad/s; bags/real_1211_1142 shows 0.003 and 0.0001 while the robot stands still
formats = rosbag2_py.ConverterOptions('cdr', 'cdr')
reader, writer = rosbag2_py.SequentialReader(), rosbag2_py.SequentialWriter()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), formats)
writer.open(rosbag2_py.StorageOptions(uri=sys.argv[2], storage_id='mcap'), formats)
topics = reader.get_all_topics_and_types()
for topic in topics:
    writer.create_topic(topic)
truth = next(t for t in topics if t.name == '/ground_truth')
writer.create_topic(rosbag2_py.TopicMetadata(id=len(topics), name='/imu', type='sensor_msgs/msg/Imu', serialization_format='cdr',
                                             offered_qos_profiles=truth.offered_qos_profiles))
random, last = np.random.default_rng(0), None
while reader.has_next():
    topic, data, received = reader.read_next()
    writer.write(topic, data, received)
    if topic != '/ground_truth':
        continue
    m = deserialize_message(data, PoseStamped)
    stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    heading = 2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w)
    if last and stamp > last[0]:
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = m.header.stamp, 'imu_link'
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity.z = (math.remainder(heading - last[1], 2 * math.pi) / (stamp - last[0])
                                  + BIAS + random.normal(0, NOISE))
        imu.linear_acceleration.z = 9.81
        writer.write('/imu', serialize_message(imu), received)
    last = stamp, heading
writer.close()
