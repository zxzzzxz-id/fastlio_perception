"""Exercise the real ROS node against a small asymmetric, synthetic map."""
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

N = 6


def room():
    # Asymmetric vertical walls and a short internal partition. True pose (10,0,0), yaw 0.
    walls = []
    for axis, fixed, lo, hi in [(0, 2.61, -1.60, 1.71), (1, 1.735, -2.49, 2.60),
                                (0, -2.43, -1.72, 0.7), (1, -1.42, -1.52, 0.73),
                                (0, -0.96, -0.55, 0.64)]:
        u, z = np.mgrid[lo:hi:0.09, -0.34:1.37:0.09]
        xy = [u, np.full_like(u, fixed)]
        walls.append(np.stack([xy[1-axis], xy[axis], z], axis=-1).reshape(-1, 3))
    return np.vstack(walls).astype('<f4')


def test(case, exe, yaml, pcd, xyz):
    log = pcd.parent / (case + '.log')
    args = [exe, '--ros-args', '--params-file', yaml]
    for kv in [f'pcd_file:={pcd}', 'startup_delay:=0.0', 'cooldown:=0.0',
               f'accumulate_frames:={N}', 'additional_accumulate_frames:=0',
               'debug_publish_clouds:=true']:
        args.extend(['-p', kv])
    if case == 'recovery':
        # With one ICP iteration, the search must already supply a good seed.
        args.extend(['-p', 'coarse_max_iterations:=1', '-p', 'coarse_fitness_threshold:=0.20'])
    if case == 'disabled':
        args.extend(['-p', 'search_enabled:=false'])
    poses, maps, batches = [], [], []
    node = rclpy.create_node('reloc_smoke_' + case)
    scan_pub = node.create_publisher(PointCloud2, '/cloud_registered_body', 10)
    tf_pub = node.create_publisher(TFMessage, '/tf', 10)
    node.create_subscription(PoseStamped, '/reloc/cloud_align', poses.append, 10)
    node.create_subscription(PointCloud2, '/reloc/debug/accumulated_raw',
                             lambda msg: batches.append(msg.header.stamp), 10)
    node.create_subscription(TFMessage, '/tf_static', lambda msg: maps.extend(
        t for t in msg.transforms if t.header.frame_id == 'map' and t.child_frame_id == 'odom'),
        QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    if case == 'overlap':
        # GICP fits the 25% inliers exactly. The other points must still count.
        xyz = np.vstack([xyz + [8*i, 0, 0] for i in range(4)]).astype('<f4')
    cloud = create_cloud_xyz32(Header(frame_id='base_link'), xyz)

    def spin(seconds, ready=lambda: False):
        until = time.monotonic() + seconds
        while time.monotonic() < until and not ready():
            if proc.poll() is not None:
                raise RuntimeError(f'relocalizer exited {proc.returncode}')
            rclpy.spin_once(node, timeout_sec=0.015)
        return ready()

    def frame(x=10., yaw=0.):
        stamp = node.get_clock().now().to_msg()
        if x is not None:
            tf = TransformStamped(header=Header(stamp=stamp, frame_id='odom'),
                                  child_frame_id='base_link')
            tf.transform.translation.x = float(x)
            tf.transform.rotation.z = math.sin(math.radians(yaw) / 2)
            tf.transform.rotation.w = math.cos(math.radians(yaw) / 2)
            tf_pub.publish(TFMessage(transforms=[tf]))
            spin(0.035)
        cloud.header.stamp = stamp
        scan_pub.publish(cloud)
        spin(0.05)

    def no_result():
        assert not poses and not maps, f'premature poses={len(poses)}, map TFs={len(maps)}'

    with log.open('w') as fd:
        proc = subprocess.Popen(args, stdout=fd, stderr=subprocess.STDOUT)
    try:
        assert spin(10, lambda: scan_pub.get_subscription_count() > 0 and
                    tf_pub.get_subscription_count() > 0 and
                    node.count_publishers('/reloc/cloud_align') > 0), 'DDS discovery timeout'
        spin(0.25)
        no_result()
        if case == 'yaw':
            for _ in range(N + 1):
                frame(None)
            spin(0.3)
            no_result()
            assert not batches, 'accumulated without an odom TF'
        if case == 'motion':
            # Keep the returns identical so only the odom motion check can reject the batch.
            for i in range(2 * N):
                frame(10. + 0.09 * (i % 2))
            for i in range(2 * N):
                frame(yaw=3.5 * (i % 2))
            spin(0.25)
            no_result()
            assert not batches, 'accumulated a complete batch during motion'
        # A pure 15 degree yaw correction at x=10 used to count as 2.61 m.
        yaw = {'yaw': 15., 'recovery': -27.5, 'outside': 0.}.get(case, 0.)
        x = {'recovery': 11.6, 'outside': 12.3}.get(case, 10.)
        for _ in range(N + 2):
            frame(x=x, yaw=yaw)
        if case == 'ambiguous':
            assert spin(5, lambda: '局部搜索候选不唯一' in log.read_text())
            no_result()
            print('PASS ambiguous: duplicate geometry rejected', flush=True)
            return
        if case == 'outside':
            # A seed near the correct solution must not bypass the original 2 m gate.
            assert spin(8, lambda: '局部搜索:' in log.read_text())
            spin(0.5)
            no_result()
            assert '相对初值平移' in log.read_text()
            print('PASS outside: rejected correction beyond prior limit', flush=True)
            return
        if case == 'overlap':
            assert spin(8, lambda: bool(re.search(r'REJECT[^\n]*overlap', log.read_text(),
                                                  re.I))), 'no explicit overlap rejection'
            spin(0.3)
            no_result()
            print('PASS overlap:', next(s for s in log.read_text().splitlines()
                                         if 'REJECT' in s and 'overlap' in s.lower()), flush=True)
            return
        assert spin(8, lambda: bool(poses and maps)), 'no accepted pose or map TF'
        for _ in range(N + 1):
            frame(x=x, yaw=yaw)
        spin(0.3)
        assert len(poses) == len(maps) == 1, (len(poses), len(maps))
        if case == 'recovery':
            assert '局部搜索:' in log.read_text(), 'missing scan search'
        if case == 'disabled':
            assert '局部搜索:' not in log.read_text(), 'search ran despite being disabled'
        p, q = poses[0].pose.position, poses[0].pose.orientation
        assert poses[0].header.frame_id == 'odom'
        err = math.dist((p.x, p.y, p.z), (10., 0., 0.))
        angle = math.degrees(2 * math.acos(min(1., abs(q.w))))
        assert err < 0.05 and angle < 1., (err, angle)
        t, r = maps[0].transform.translation, maps[0].transform.rotation
        assert (t.x, t.y, t.z, r.x, r.y, r.z, abs(r.w)) == (0., 0., 0., 0., 0., 0., 1.)
        print(f'PASS {case}: one pose and identity map TF, error {err:.4f} m / {angle:.3f} deg',
              flush=True)
    except BaseException:
        print(log.read_text()[-3500:], file=sys.stderr)
        raise
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        node.destroy_node()


if __name__ == '__main__':
    exe, yaml = sys.argv[1:]
    xyz = room()
    with tempfile.TemporaryDirectory() as tmp:
        os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=tmp,
                          RCUTILS_LOGGING_BUFFERED_STREAM='0', RCUTILS_COLORIZED_OUTPUT='0')
        pcd = Path(tmp) / 'room.pcd'
        for i, case in enumerate(('yaw', 'overlap', 'motion', 'recovery', 'outside',
                                  'ambiguous', 'disabled')):
            # Two identical copies at equal distances from the prior give tied peaks.
            offsets = (8.8, 11.2) if case == 'ambiguous' else (10.,)
            target = np.vstack([xyz + [x, 0., 0.] for x in offsets])
            with pcd.open('wb') as f:
                f.write(('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                         f'WIDTH {len(target)}\nHEIGHT 1\nPOINTS {len(target)}\nDATA binary\n').encode())
                target.astype('<f4').tofile(f)
            os.environ['ROS_DOMAIN_ID'] = str(170 + os.getpid() % 40 + i)
            rclpy.init(args=[])
            try:
                test(case, exe, yaml, pcd, xyz)
            finally:
                rclpy.shutdown()
