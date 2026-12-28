"""Replay physical starts and the first brake hold without ROS publishers."""
import argparse
from collections import Counter
import math
from pathlib import Path
from statistics import median

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py as bag
from rosidl_runtime_py.utilities import get_message
import yaml

from lane_vision.start import placement
from lane_vision.vision import LaneDetector
from lidar_perception.roadworks import scan_quality
from object_detection.vision.traffic_light_detector import StartLightDetector


def replay(path):
    p = {}
    root = Path(__file__).resolve().parents[2]/'src/robocar_lane/config'
    for file in [root/'lane.yaml', root/'race.yaml', root/'race_robot.yaml', path/'lane.yaml']:
        p.update(yaml.safe_load(file.read_text())['lane_follower']['ros__parameters'])
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path/'bag'), storage_id='mcap'),
                bag.ConverterOptions('cdr', 'cdr'))
    topics = ['/camera/image_raw/compressed', '/camera/camera_info', '/mission/manager/status',
              '/scan', '/odom']
    types = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in topics}
    reader.set_filter(bag.StorageFilter(topics=topics))
    count = Counter()
    light = StartLightDetector()
    start = hold = info = detector = None
    phase = 'WAIT_GREEN'
    angles = []
    errors = []
    while reader.has_next():
        name, raw, _, t = reader.read_next_ext()
        msg = deserialize_message(raw, types[name])
        if name == topics[1]:
            info = msg
            continue
        if name == topics[2]:
            phase = msg.data
            if phase == 'BRAKE_HOLD':
                hold = t
            continue
        if name == '/scan':
            count['bad_scan'] += bool(scan_quality(msg, p)[0])
            count['scan'] += 1
            continue
        if name == '/odom':
            count['odom'] += 1
            continue
        if info is None:
            continue
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if start is None:
            start = t
            original = LaneDetector(info.k, info.d, p)
        if phase == 'WAIT_GREEN' and t-start < 12e9 and count['frames'] % 5 == 0:
            place = placement(frame, info.k, info.d, p)
            count['sample'] += 1
            if place:
                angles.append(place.pitch)
                count['aligned'] += not place.hint()
                detector = LaneDetector(info.k, info.d, dict(p, camera_pitch=median(angles)))
        if phase == 'WAIT_GREEN':
            lamp = light.detect(frame)
            if lamp:
                count[lamp['class_name']] += 1
        count['frames'] += 1
        at_start = phase in ('WAIT_GREEN', 'ACCELERATE')
        before = original.detect(frame, start=at_start).error
        after = detector.detect(frame, start=at_start).error if detector else None
        count['old'] += before is not None
        count['new'] += after is not None
        if phase == 'BRAKE_HOLD' and t-hold > 500_000_000:
            count['held'] += 1
            count['old_hold'] += before is not None
            if after is not None:
                errors.append(after)
    print(path.name, f'pitch={math.degrees(median(angles)):.2f}°' if angles else 'no pitch',
          f'placement={len(angles)}/{count["sample"]} aligned={count["aligned"]}',
          f'R/G={count["traffic_light_red"]}/{count["traffic_light_green"]}',
          f'targets={count["old"]}->{count["new"]}/{count["frames"]}',
          f'hold={count["old_hold"]}->{len(errors)}/{count["held"]}',
          f'error={median(errors):+.3f}m' if errors else '',
          f'bad scans={count["bad_scan"]}/{count["scan"]} odom={count["odom"]}')
    if path.name.startswith('20261228T054451Z-race-130-'):
        assert count['old_hold'] == 0 and len(errors) == count['held'] == 217
        assert abs(median(errors)) < .05


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    cv2.setNumThreads(1)
    for run in parser.parse_args().runs:
        replay(run)
