"""Passive C1 check. Run in an isolated container with only the lidar attached."""
from collections import Counter
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from lidar_perception.roadworks import blocked, scan_points, scan_quality


def main():
    rclpy.init()
    node = rclpy.create_node('lap_lidar_check', start_parameter_services=False)
    scans = []
    node.create_subscription(LaserScan, '/scan', lambda m: scans.append(
        (node.get_clock().now().nanoseconds, m)), qos_profile_sensor_data)
    end = time.monotonic()+8
    started = False
    while time.monotonic() < end and len(scans) < 101:
        rclpy.spin_once(node, timeout_sec=.1)
        if scans and not started:
            started = True
            end = time.monotonic() + 10.
    if len(scans) < 2:
        raise SystemExit('Нет потока /scan')
    for topic in ('/cmd_vel', '/ap/cmd_vel'):
        count = node.count_publishers(topic)
        print(topic, 'publishers:', count)
        if count:
            raise SystemExit('Неизолированный граф')
    p = {'laser_x': -.130, 'laser_yaw': math.pi}
    stamps, ages, shares, gaps, short = [], [], [], [], []
    reasons = Counter()
    filtered = obstacles = 0
    for receipt, m in scans:
        stamp = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
        age = (receipt-stamp)*1e-9
        reason, share, gap = scan_quality(m, p)
        if m.header.frame_id != 'laser_frame' or not 0 <= age <= .4:
            reason = 'stamp_or_frame'
        if stamps and stamp <= stamps[-1]:
            reason = 'out_of_order'
        reasons[reason or 'valid'] += 1
        stamps.append(stamp)
        ages.append(age)
        shares.append(share)
        gaps.append(math.degrees(gap))
        short.extend(v for v in m.ranges if v < m.range_min)
        pts = scan_points(m, {**p, 'filter_c1_outliers': True})
        if pts is not None and reason in ('', 'below_min'):
            filtered += 1
            obstacles += int(blocked(pts, .30, 0., .021, lap=True))
    intervals = np.diff(stamps)*1e-9
    if len(sys.argv) > 1:
        np.savez_compressed(sys.argv[1], stamp_ns=stamps, age_s=ages,
                            ranges=np.array([row.ranges for _, row in scans], np.float32),
                            angle_min=m.angle_min, angle_increment=m.angle_increment,
                            range_min=m.range_min, range_max=m.range_max)
    print(f'{len(scans)} scans, {len(m.ranges)} rays, range_min={m.range_min:.3f} m, '
          f'{1/intervals.mean() if intervals.mean() > 0 else 0.:.2f} Hz, '
          f'gap={intervals.max():.3f} s, age={max(ages):.3f} s')
    print(f'min usable={min(shares):.2%}, max blind ahead={max(gaps):.2f} degrees')
    print('strict:', dict(reasons), 'short rays:', len(short), 'min m:', min(short, default=None))
    print('C1 isolated: accepted', filtered, 'of which blocked on straight:', obstacles)
    node.destroy_node()
    rclpy.shutdown()
    if reasons['valid'] != len(scans) or intervals.max() > .55 or len(scans) < 80:
        raise SystemExit(3)


if __name__ == '__main__':
    if os.path.exists('/dev/ttyS3'):
        raise SystemExit('Запускайте только в изолированном контейнере лидара')
    with subprocess.Popen(['ros2', 'launch', 'robocar_hardware', 'sensors.launch.py',
                           'camera:=false'], start_new_session=True) as driver:
        try:
            main()
        finally:
            driver.send_signal(signal.SIGINT)
            try:
                driver.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(driver.pid, signal.SIGTERM)
                try:
                    driver.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(driver.pid, signal.SIGKILL)
