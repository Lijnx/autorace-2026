"""Replay post-slalom JPEGs with recorded odometry; no ROS publishers."""
import argparse
from copy import copy
import math
from pathlib import Path

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py as bag
from rosidl_runtime_py.utilities import get_message
import yaml

from lane_vision.vision import LaneDetector
from mission_handlers.mission.mission_manager import MissionManager


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def check_dropout(race, lane, detector, stamp_s):
    """Simulate missing masks and a two-second stationary pause at this pose."""
    edges = copy(race.edges)
    edges.trace = edges.trace.copy()
    edges.samples = {color: samples.copy() for color, samples in edges.samples.items()}
    blank = copy(lane)
    blank.yellow = np.zeros_like(lane.yellow)
    blank.white = np.zeros_like(lane.white)
    detector.select_target(blank)
    edges.observe(stamp_s, race.travel, race.pose, blank, detector, race.p)
    error = edges.target(race.pose, race.travel, stamp_s+2., race.p)
    assert edges.target(race.pose, race.travel+.13, stamp_s+2., race.p) is None
    assert edges.target(race.pose, race.travel, stamp_s+4.1, race.p) is None
    return error


def replay(path):
    root = Path(__file__).resolve().parents[2]/'src/robocar_lane/config'
    p = {}
    for config in (root/'lane.yaml', root/'race.yaml', root/'race_robot.yaml', path/'lane.yaml'):
        p.update(yaml.safe_load(config.read_text())['lane_follower']['ros__parameters'])
    race = MissionManager(p, supervised_start=True)
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path/'bag'), storage_id='mcap'),
                bag.ConverterOptions('cdr', 'cdr'))
    topics = ['/camera/image_raw/compressed', '/camera/camera_info', '/mission/manager/status',
              '/odom']
    types = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types()
             if x.name in topics}
    reader.set_filter(bag.StorageFilter(topics=topics))
    detector = None
    before, after = [], []
    dropout = {29: (.21, .255)} if path.name.startswith('20261228T091845Z-race-137-') else {}
    if path.name.startswith('20261228T094235Z-race-140-'):
        dropout = {27: (.13, .18), 267: (-.055, .055)}
    while reader.has_next():
        name, raw, recv, _ = reader.read_next_ext()
        msg = deserialize_message(raw, types[name])
        if name == topics[1] and detector is None:
            detector = LaneDetector(msg.k, msg.d, p)
        elif name == topics[2] and msg.data == 'TO_GATE' and race.start is None:
            race.change('to_gate')
            race.start = recv*1e-9
        elif name == '/odom':
            q, a = msg.pose.pose.orientation, msg.pose.pose.position
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            race.odom(stamp(msg), (a.x, a.y, yaw), msg.twist.twist.linear.x,
                      msg.twist.twist.angular.z)
        elif name == topics[0] and race.start is not None:
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            lane = detector.detect(frame)
            if len(before) in dropout:
                lo, hi = dropout[len(before)]
                predicted = check_dropout(race, lane, detector, stamp(msg))
                print('simulated dropout at frame', len(before), 'target (m):', predicted)
                assert predicted is not None and lo <= predicted <= hi
            before.append(lane.error)
            race.image(stamp(msg), lane, detector, frame)
            after.append(lane.error)
    if not after:
        raise ValueError(f'No TO_GATE frames: {path}')
    print(path.name, 'targets', len(before)-before.count(None), '->',
          len(after)-after.count(None), '/', len(after))
    if path.name.startswith('20261228T091845Z-race-137-'):
        assert len(after) == 419 and None not in after
        assert all(.21 <= x <= .255 for x in after[28:])
    if path.name.startswith('20261228T094235Z-race-140-'):
        # After this interval the recording already turns into the occupied bay.
        assert all(x is not None for x in after[:291])
        assert max(map(abs, after[267:291])) <= .055
        print('parking approach median (m):', np.median(before[267:291]), '->',
              np.median(after[267:291]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    cv2.setNumThreads(1)
    for run in parser.parse_args().runs:
        replay(run)
