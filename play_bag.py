"""等待感知链路建立订阅，再由 rosbag2 接管当前进程。"""
import os
from pathlib import Path
import sys
import time

import rclpy


def play(bag, mode):
    required = [('/livox/lidar', 'fast_lio'), ('/livox/imu', 'fast_lio')]
    if mode == 'reloc':
        required.append(('/cloud_registered_body', 'icp_relocalizer'))
    if mode == 'reloc' and os.environ.get('DIFF_OBSTACLES', '1') == '1':
        required.append(('/cloud_registered', 'map_difference'))
    else:
        required.append(('/livox/lidar', 'ground_segmentation'))

    rclpy.init(args=[])
    node = rclpy.create_node('bag_start')
    try:
        deadline = time.monotonic() + 60
        while rclpy.ok():
            missing = [(topic, name) for topic, name in required
                       if not any(sub.node_name == name
                                  for sub in node.get_subscriptions_info_by_topic(topic))]
            if not missing:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(f'等待录包订阅超时 {missing}')
            rclpy.spin_once(node, timeout_sec=0.1)
        else:
            return
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    print(f'开始回放 {bag}', flush=True)
    os.execlp('ros2', 'ros2', 'bag', 'play', str(bag), '--clock', '--disable-keyboard-controls',
              '--topics', '/livox/lidar', '/livox/imu')


if __name__ == '__main__':
    play(Path(sys.argv[1]), sys.argv[2])
