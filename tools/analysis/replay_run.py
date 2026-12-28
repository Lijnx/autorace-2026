"""Inspect a local robot run without publishing anything to ROS."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from ardupilot_msgs.msg import Status
import cv2
from geometry_msgs.msg import TwistStamped
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py as bag
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from std_msgs.msg import String
import yaml

from lane_vision.vision import LaneDetector
from lidar_perception.roadworks import scan_quality
from object_detection.vision.traffic_light_detector import TrafficLightDetector


def replay(path, output=None):
    p = {}
    configs = Path(__file__).resolve().parents[2]/'src/robocar_lane/config'
    for config in [configs/f'{name}.yaml' for name in ('lane', 'race', 'race_robot')] + [
            path/'lane.yaml']:
        p.update(yaml.safe_load(config.read_text())['lane_follower']['ros__parameters'])
    if output:
        output.mkdir(parents=True, exist_ok=True)
    print((path/'run.json').read_text())
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path/'bag'), storage_id='mcap'),
                bag.ConverterOptions('', ''))
    images = '/camera/image_raw/compressed'
    counts, lights, scans, strict = Counter(), Counter(), Counter(), Counter()
    light_detector = TrafficLightDetector()
    replay_lights, errors = Counter(), Counter()
    detector = previous = status = None
    phase = 'waiting'
    good = decoded = 0
    speed = spin = gap = 0.
    saved = set()
    while reader.has_next():
        name, raw, stamp, *_ = reader.read_next_ext()
        counts[name] += 1
        if name == '/camera/camera_info' and detector is None:
            msg = deserialize_message(raw, CameraInfo)
            detector = LaneDetector(msg.k, msg.d, p)
        elif name == images:
            msg = deserialize_message(raw, CompressedImage)
            t = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
            if previous is not None:
                gap = max(gap, (t-previous)*1e-9)
            previous = t
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError(f'Bad image: {t}')
            decoded += 1
            if detector is None:
                continue
            start = phase in ('waiting', 'wait_green', 'accelerate', 'invalid_scan', 'stale_scan')
            lane = detector.detect(frame, finish=phase in ('finish', 'cross_line'), start=start)
            if start:
                light = light_detector.detect(frame)
                replay_lights[light['class_name'] if light else 'unknown'] += 1
                errors[lane.error] += 1
            good += lane.error is not None
            key = phase, lane.error is not None
            if output and key not in saved:
                saved.add(key)
                if not cv2.imwrite(str(output/f'{t}-debug.png'), detector.debug(frame, lane)):
                    raise OSError('Cannot write debug image')
        elif name == '/scan':
            msg = deserialize_message(raw, LaserScan)
            strict[scan_quality(msg, dict(p, filter_c1_outliers=False))[0] or 'valid'] += 1
            scans[scan_quality(msg, p)[0] or 'valid'] += 1
        elif name == '/ap/twist/filtered':
            twist = deserialize_message(raw, TwistStamped).twist
            speed = max(speed, math.hypot(twist.linear.x, twist.linear.y))
            spin = max(spin, abs(twist.angular.z))
        elif name == '/ap/status':
            msg = deserialize_message(raw, Status)
            if status != (msg.mode, msg.armed):
                status = msg.mode, msg.armed
                print(stamp, 'mode, armed:', status)
        elif name == '/mission/traffic_light/status':
            lights[deserialize_message(raw, String).data] += 1
        elif name == '/lane/status':
            phase = deserialize_message(raw, String).data
            print(stamp, phase)
    print(f'Images: {decoded}, max gap {gap:.3f} s, lane targets (replay): {good}')
    print('C1 strict:', strict, 'current:', scans)
    print('Light:', lights, f'AP peaks: {speed:.4f} m/s, {spin:.4f} rad/s')
    print('Start replay:', replay_lights, 'lane error (m):', errors.most_common(8))
    print('Topics:', counts)
    if (path/'result.txt').exists():
        print('Result:', (path/'result.txt').read_text().strip())
    expected = json.loads((path/'summary.json').read_text())
    if any(counts[k] != n for k, n in expected.items() if k.startswith('/')):
        raise ValueError('Message count mismatch')
    if not decoded or not detector or not scans or not counts['/odom']:
        raise ValueError('Missing required data')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    replay(args.run, args.output)
