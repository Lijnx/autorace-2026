"""Replay image screening and measured lap velocities, without a live ROS graph."""
import argparse
from collections import Counter
from pathlib import Path

import cv2
from geometry_msgs.msg import TwistStamped
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from nav_msgs.msg import Odometry

from lane_vision.camera_guard import MIN_EDGE_SHARE, edge_share
from robocar_hardware.odometry import Sample
from robocar_hardware.track import valid_lap_velocity


IMAGE = '/camera/image_raw/compressed'
STAGE = '/autorace_lap/stage'


def replay(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[IMAGE, STAGE, '/odom', '/cmd_vel']))
    images = rejected = moving = invalid = 0
    smallest = None
    stage = 'unknown'
    commanded = 0.
    lateral = Counter()
    while reader.has_next():
        topic, data, *_ = reader.read_next_ext()
        if topic == IMAGE:
            msg = deserialize_message(data, CompressedImage)
            image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError(f'Cannot decode image {images} in {path}')
            share = edge_share(image.reshape(len(image), -1))
            images += 1
            rejected += share < MIN_EDGE_SHARE
            smallest = share if smallest is None else min(smallest, share)
        elif topic == STAGE:
            stage = deserialize_message(data, String).data
        elif topic == '/cmd_vel':
            commanded = deserialize_message(data, TwistStamped).twist.linear.x
        elif topic == '/odom' and commanded > 0:
            twist = deserialize_message(data, Odometry).twist.twist
            row = Sample(0, 0, 0., 0., 0., twist.linear.x, twist.linear.y, twist.angular.z, 0.)
            moving += 1
            invalid += not valid_lap_velocity(row)
            if abs(row.vy_m_s) > .04:
                lateral[stage] += 1
    print(path.name, f'images={images}, rejected={rejected}, min_edge_share={smallest}; '
          f'odom_after_forward_command={moving}, outside_limits={invalid}, '
          f'old_lateral_limit={dict(lateral)}', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', nargs='+', type=Path)
    cv2.setNumThreads(1)
    for bag in parser.parse_args().bags:
        replay(bag)
