"""Check the prior map, one-shot localization and live obstacle outputs on a local bag.

Run in a sourced workspace with MAP BAG NEW_LOG_DIRECTORY.
"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from contextlib import contextmanager

pcd, bag, output = (Path(p).resolve() for p in sys.argv[1:])
assert pcd.is_file() and bag.is_dir()
output.mkdir(parents=True, exist_ok=False)


@contextmanager
def launch(cmd, log, env):
    with (output/log).open('w') as f:
        p = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT,
                             start_new_session=True)
        try:
            yield p
        finally:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:
                    p.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGTERM)
                    p.wait(timeout=8)


os.environ.update(ROS_DOMAIN_ID='184', ROS_LOCALHOST_ONLY='1', MAP_PCD=str(pcd),
                  ROS_LOG_DIR=str(output/'ros'), USE_SIM_TIME='true', USE_RVIZ='false')

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray

rclpy.init()
node = rclpy.create_node('check_perception')
counts = {}
static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def observe(topic, msg):
    if isinstance(msg, OccupancyGrid):
        if not msg.data or len(msg.data) != msg.info.width * msg.info.height:
            return
        if topic in ('/map', '/segmentation/obstacle_grid') and 100 not in msg.data:
            return
        if topic not in counts:
            print(topic, msg.header.frame_id, msg.info.width, msg.info.height,
                  round(msg.info.resolution, 4), flush=True)
    elif isinstance(msg, PointCloud2) and not msg.width:
        return
    elif isinstance(msg, Marker):
        if (msg.header.frame_id != 'base_link' or msg.type != Marker.LINE_STRIP
                or not msg.frame_locked or len(msg.points) != 5 or msg.points[0] != msg.points[-1]):
            return
    elif isinstance(msg, MarkerArray) and not msg.markers:
        return
    counts[topic] = counts.get(topic, 0) + 1


topics = {'/map': OccupancyGrid, '/Odometry': Odometry,
          '/terrain/type': OccupancyGrid, '/terrain/direction': OccupancyGrid,
          '/terrain/colored': PointCloud2, '/terrain/markers': MarkerArray,
          '/chassis_outline': Marker,
          '/segmentation/ground': PointCloud2, '/segmentation/obstacle': PointCloud2,
          '/segmentation/obstacle_grid': OccupancyGrid}
for topic, kind in topics.items():
    node.create_subscription(kind, topic, lambda msg, t=topic: observe(t, msg),
                             static_qos if topic.startswith(('/map', '/terrain/')) else qos_profile_sensor_data)

success = False
try:
    command = ['./launch_perception.sh']
    if bag == Path('rosbag_home/test1').resolve():
        command.append('--replay-test1')
    with launch(command, 'reloc.log', os.environ) as ros:
        time.sleep(4)
        with launch(['ros2', 'bag', 'play', str(bag), '--clock', '--disable-keyboard-controls',
                     '--rate', '0.8'], 'play.log', os.environ) as play:
            end = time.monotonic() + 45
            while time.monotonic() < end and ros.poll() is None and play.poll() is None:
                rclpy.spin_once(node, timeout_sec=.2)
                if counts.keys() == topics.keys() and '重定位成功' in (output/'reloc.log').read_text(errors='replace'):
                    success = True
                    break
finally:
    node.destroy_node()
    rclpy.shutdown()
print('Received nonempty messages:', counts)
for line in (output/'reloc.log').read_text(errors='replace').splitlines():
    if '重定位成功' in line or '读取先验地图' in line:
        print(line)
sys.exit(0 if success else 1)
