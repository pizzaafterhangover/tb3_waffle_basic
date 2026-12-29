"""Copy a bag keeping only SLAM inputs and ground truth, without the recorded map->odom TF."""
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from tf2_msgs.msg import TFMessage

src, dst = sys.argv[1:3]
KEEP = ['/clock', '/scan', '/odom', '/tf', '/tf_static', '/imu', '/ground_truth', '/isaac/base_pose']
cdr = rosbag2_py.ConverterOptions('cdr', 'cdr')
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=src, storage_id='mcap'), cdr)
writer = rosbag2_py.SequentialWriter()
writer.open(rosbag2_py.StorageOptions(uri=dst, storage_id='mcap'), cdr)
for t in reader.get_all_topics_and_types():
    if t.name in KEEP:
        writer.create_topic(t)
reader.set_filter(rosbag2_py.StorageFilter(topics=KEEP))
removed = 0
while reader.has_next():
    topic, data, stamp = reader.read_next()
    if topic == '/tf':
        msg = deserialize_message(data, TFMessage)
        kept = [x for x in msg.transforms if x.header.frame_id.lstrip('/') != 'map']
        removed += len(msg.transforms) - len(kept)
        if not kept:
            continue
        if len(kept) != len(msg.transforms):
            msg.transforms = kept
            data = serialize_message(msg)
    writer.write(topic, data, stamp)
assert removed, 'no map->* transform found; is this the right bag?'
print('removed map transforms:', removed)
