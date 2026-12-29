"""Replay parking approach and surveys from the two 25 December peer logs.

The reference stage selects a recording interval only; /autorace_lap/free_cell
is used exclusively to score the result. The bags have zero K; use the peer
calibration from autorace_lane/config/robocar_real.yaml at 97c1b6d.
"""
import argparse
import math
from pathlib import Path

import cv2
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

from lane_vision.vision import LaneDetector
from lidar_perception.roadworks import scan_points
from mission_handlers.parking.station import Parking
from robocar_hardware.odometry import Sample
from robocar_hardware.track import valid_lap_velocity


def replay(path):
    p = {}
    for profile in ('lane', 'race', 'race_robot'):
        config = Path('src/robocar_lane/config') / (profile+'.yaml')
        p.update(yaml.safe_load(config.read_text())['lane_follower']['ros__parameters'])
    p.update(camera_pitch=.1774, camera_xyz=[.0619, -.0033, .0914], require_red=True)
    detector = LaneDetector([241.664, 0., 320., 0., 241.664, 240., 0., 0., 1.], [], p)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[
        '/autorace_lap/stage', '/autorace_lap/free_cell', '/tf_static', '/scan', '/odom',
        '/camera/image_raw/compressed']))
    samples = []
    start = reference = pose = approach_m = None
    station = Parking(p)
    travel = held = 0.
    stage = ''
    mount = False
    stationary = None
    pivots = old_rejects = rejects = 0
    while reader.has_next():
        name, raw, stamp, *_ = reader.read_next_ext()
        if name == '/tf_static':
            for frame in deserialize_message(raw, TFMessage).transforms:
                if frame.child_frame_id == 'laser_frame':
                    q = frame.transform.rotation
                    p.update(laser_x=frame.transform.translation.x, laser_yaw=2*math.atan2(q.z, q.w))
                    mount = True
        elif name == '/autorace_lap/stage':
            stage = deserialize_message(raw, String).data
            if stage == 'parking/selecting':
                start = stamp
                stationary = None
                held = 0.
        elif name == '/odom':
            odom = deserialize_message(raw, Odometry)
            msg = odom.pose.pose
            v = odom.twist.twist
            if stage == 'parking/survey_turn':
                row = Sample(stamp, stamp, 0., 0., 0., v.linear.x, v.linear.y, v.angular.z, 0.)
                pivots += 1
                old_rejects += not valid_lap_velocity(row)
                rejects += not valid_lap_velocity(row, pivot=True)
            if abs(v.linear.x) > .005 or abs(v.angular.z) > .025:
                stationary = None
            elif stationary is None:
                stationary = stamp
            held = (stamp-stationary)*1e-9 if stationary is not None else 0.
            q = msg.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            point = msg.position.x, msg.position.y, yaw
            if stage == 'to_parking' and pose is not None:
                travel += math.dist(point[:2], pose[:2])
            pose = point
        elif name == '/autorace_lap/free_cell':
            reference = deserialize_message(raw, String).data
            if start and reference in ('left', 'right'):
                break
        elif start and stamp >= start:
            samples.append(((stamp-start)*1e-9, name, raw, pose, held))
        elif (name.endswith('compressed') and stage == 'to_parking' and station.origin is None
              and travel >= p['parking_after_m']):
            image = decode_image(raw)
            station.approach(pose, detector.detect(image).white, detector)
            if station.origin is not None:
                approach_m = travel
    if not mount or not samples or reference not in ('left', 'right') or approach_m is None:
        raise ValueError(f'Incomplete survey in {path}')
    if approach_m > p['parking_limit_m']:
        raise ValueError('Late approach detection')
    frames = scans = valid = 0
    result = None
    choice_at = None
    for t, name, raw, pose, held in samples:
        if name == '/scan':
            scans += 1
            points = scan_points(deserialize_message(raw, LaserScan), p)
            if points is None:
                station.reset_observations()
                continue
            valid += 1
            if held >= .20:
                station.scan(pose, points)
        else:
            frames += 1
            if held >= .20:
                image = decode_image(raw)
                station.image(pose, detector.detect(image).road, image, detector)
        if held >= .35 and station.select(t):
            if choice_at is None:
                choice_at = t
            result = ('left', 'right')[station.cell] if station.cell is not None else 'skip'
            if result != reference:
                raise ValueError(f'Incorrect choice at {t:.3f} s')
        elif choice_at is not None:
            raise ValueError(f'Lost choice at {t:.3f} s')
    print(path.name, f'approach={approach_m:.3f}, near={station.near:.3f}, '
          f'frames={frames}, scans={valid}/{scans}, choice={result}, '
          f'source={station.source}, reference={reference}, choice_at={round(choice_at, 3) if choice_at else None}, '
          f'pivot_samples={pivots}, rejected={old_rejects}->{rejects}')
    if result != reference or rejects or not pivots:
        raise ValueError('Parking choice mismatch')


def decode_image(raw):
    jpeg = deserialize_message(raw, CompressedImage)
    return cv2.imdecode(np.frombuffer(jpeg.data, np.uint8), cv2.IMREAD_COLOR)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', nargs='+', type=Path)
    for bag in parser.parse_args().bags:
        replay(bag)
