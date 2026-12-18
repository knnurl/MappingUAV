"""Publish the LIO trajectory from a bag as a latched nav_msgs/Path on /flight_path (for RViz)."""
import sys, rclpy, rosbag2_py
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

bag = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/Odometry']))
path = Path(); path.header.frame_id = 'camera_init'
while r.has_next():
    _, data, _ = r.read_next()
    o = deserialize_message(data, Odometry)
    ps = PoseStamped(); ps.header = o.header; ps.header.frame_id = 'camera_init'; ps.pose = o.pose.pose
    path.poses.append(ps)
rclpy.init(); n = rclpy.create_node('flight_path_pub')
pub = n.create_publisher(Path, '/flight_path', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
path.header.stamp = n.get_clock().now().to_msg(); pub.publish(path)
print('published %d poses on /flight_path' % len(path.poses), flush=True)
rclpy.spin(n)
