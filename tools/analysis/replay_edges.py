"""Replay post-slalom JPEGs with recorded odometry; no ROS publishers."""
import argparse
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
    if path.name.startswith('20261228T104823Z-race-141-'):
        # A white divider appears to the left of the yellow tape during a right turn.
        assert len(after) == 908
        assert all(x is not None and -.12 <= x <= -.08 for x in after[612:])
        assert after[619:622] == before[619:622]
    if path.name.startswith('20261229T022156Z-race-146-'):
        # Glare replaces the real right edge just before the 25 s pause.
        assert len(after) == 866 and None not in after
        assert all(-.10 <= x <= -.06 for x in after[483:])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    cv2.setNumThreads(1)
    for run in parser.parse_args().runs:
        replay(run)
