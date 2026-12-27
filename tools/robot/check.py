"""Read-only, bounded subscriber for the isolated preview container."""
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String


def main():
    seconds = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    if not 1 <= seconds <= 120:
        raise SystemExit('Duration must be between 1 and 120 seconds')
    if Path('/dev/ttyS3').exists():
        raise SystemExit('Pixhawk must be isolated during preview')
    rclpy.init()
    node = rclpy.create_node('preview_check', start_parameter_services=False)
    topics = {}
    if Path('/dev/video0').exists():
        topics.update({'/camera/image_raw': Image, '/camera/camera_info': CameraInfo})
    if Path('/dev/ttyS0').exists():
        topics['/scan'] = LaserScan
    detector = os.environ.get('ROBOCAR_DETECTOR')
    if detector:
        from vision_msgs.msg import Detection2DArray
        topics['/perception/detections'] = Detection2DArray

    stamps = {name: [] for name in topics}
    last = {}
    status = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/lane/status', lambda m: last.update(status=m.data), status)

    def received(name, msg):
        stamp = msg.header.stamp
        stamps[name].append(stamp.sec * 10**9 + stamp.nanosec)
        last[name] = msg

    for name, msg_type in topics.items():
        node.create_subscription(msg_type, name, lambda m, n=name: received(n, m),
                                 qos_profile_sensor_data)

    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        for topic in ('/cmd_vel', '/ap/cmd_vel', '/state_machine/cmd_vel_raw'):
            if node.count_publishers(topic):
                raise SystemExit(f'Unexpected command publisher: {topic}')

    print('Command publishers: 0. Lane status:', last.get('status', 'missing'))
    ok = last.get('status') in {
        'preview', 'lost_lane', 'stale_camera', 'stale_scan', 'invalid_scan', 'obstacle',
    }
    if not topics:
        ok &= last.get('status') == 'stale_camera'
    if '/camera/image_raw' in topics and 'ROBOCAR_CAMERA_FOCUS' in os.environ:
        expected = os.environ['ROBOCAR_CAMERA_FOCUS']
        focus = subprocess.check_output(
            ['v4l2-ctl', '-d', '/dev/video0', '-C', 'focus_automatic_continuous,focus_absolute'],
            text=True, timeout=3).splitlines()
        print('V4L2:', ', '.join(focus))
        ok &= 'focus_automatic_continuous: 0' in focus and f'focus_absolute: {expected}' in focus
    for name, times in stamps.items():
        if len(times) < 2 or any(b <= a for a, b in zip(times, times[1:])):
            print(name, 'missing or timestamps not increasing')
            ok = False
            continue
        hz = (len(times) - 1) * 1e9 / (times[-1] - times[0])
        gap = max(b - a for a, b in zip(times, times[1:])) / 1e9
        age = (node.get_clock().now().nanoseconds - times[-1]) / 1e9
        print(f'{name}: {len(times)} messages, {hz:.2f} Hz, max gap {gap:.3f} s, '
              f'last age {age:.3f} s')
        msg = last[name]
        if name == '/perception/detections':
            print(f'  {detector}: {[d.id for d in msg.detections]}')
            ok &= (node.count_publishers(name) == 1 and gap <= .45 and 0 <= age <= .45)
        elif isinstance(msg, Image):
            print(f'  {msg.width}x{msg.height} {msg.encoding}')
            ok &= (msg.width, msg.height, msg.encoding) == (640, 480, 'bgr8')
        elif isinstance(msg, CameraInfo):
            print(f'  {msg.width}x{msg.height} {msg.distortion_model} fx={msg.k[0]} fy={msg.k[4]}')
            ok &= (msg.width, msg.height) == (640, 480)
            if not (all(math.isfinite(x) for x in (*msg.k, *msg.d)) and
                    msg.k[0] > 0 and msg.k[4] > 0):
                print('  Camera calibration required for lane detection')
                ok = False
        else:
            valid = sum(math.isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges)
            print(f'  {msg.header.frame_id}: {valid}/{len(msg.ranges)} valid beams')
            ok &= valid > 0 and msg.header.frame_id == 'laser_frame'
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
