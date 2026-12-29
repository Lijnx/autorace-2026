"""Passive race recorder. Encoding and filesystem I/O run outside the controller."""
from collections import Counter
from contextlib import contextmanager
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import select
import shutil
import subprocess
import sys
import tempfile
import time


@contextmanager
def recording(domain, boot, mode, root=Path('/runs'), *, lane=Path('/lane.yaml'),
              no_light=False, no_gate=False):
    # Missing storage must not disable the race or interrupt an active drive.
    path = process = None
    result = 'completed'
    try:
        if shutil.disk_usage(root).free < 2 * 1024**3:
            raise OSError('свободно меньше 2 ГиБ')
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        path = Path(tempfile.mkdtemp(dir=root, prefix=f'{stamp}-{mode}-{boot}-'))
        info = dict(domain=domain, boot=boot, mode=mode, image=os.getenv('ROBOCAR_IMAGE_ID'))
        if mode in ('race', 'parking'):
            info.update(no_light=no_light, no_gate=no_gate)
        (path/'run.json').write_text(json.dumps(info))
        for config in (lane, Path('/camera.yaml')):
            if config.is_file():
                shutil.copyfile(config, path/config.name)
        process = subprocess.Popen(
            [sys.executable, '-Bu', '-m', __name__, str(path), mode],
            stdin=subprocess.PIPE, start_new_session=True)
        print(f'Запись: local/runs/{path.name}', flush=True)
    except OSError as exc:
        path = None
        print(f'ВНИМАНИЕ: запись не запущена: {exc}', file=sys.stderr)
    try:
        yield path
    except BaseException as exc:
        result = str(exc) or type(exc).__name__
        raise
    finally:
        if process is not None:
            # EOF also closes the bag after an unexpected loss of the parent.
            process.stdin.close()
            try:
                if process.wait(timeout=6) or not (path/'summary.json').is_file():
                    print('ВНИМАНИЕ: запись неполная.', file=sys.stderr)
            except subprocess.TimeoutExpired:
                print('Проверьте завершение записи.', file=sys.stderr)
            try:
                (path/'result.txt').write_text(result+'\n')
            except OSError as exc:
                print(f'Ошибка сохранения результата: {exc}', file=sys.stderr)


def record(path, mode):
    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    import rosbag2_py as bag
    from rosidl_runtime_py.utilities import get_message
    from sensor_msgs.msg import CompressedImage, Image

    cv2.setNumThreads(1)
    os.nice(5)
    rclpy.init(args=[])
    node = rclpy.create_node('race_recorder', start_parameter_services=False)
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(path/'bag'), storage_id='mcap',
                                   max_cache_size=8*1024**2), bag.ConverterOptions('', ''))
    image = '/camera/image_raw/compressed'
    counts = Counter()
    topics = {
        image: 'sensor_msgs/msg/CompressedImage',
        '/camera/camera_info': 'sensor_msgs/msg/CameraInfo',
        '/scan': 'sensor_msgs/msg/LaserScan',
        '/odom': 'nav_msgs/msg/Odometry',
        '/tf': 'tf2_msgs/msg/TFMessage',
        '/ap/time': 'builtin_interfaces/msg/Time',
        '/ap/status': 'ardupilot_msgs/msg/Status',
        '/ap/pose/filtered': 'geometry_msgs/msg/PoseStamped',
        '/ap/twist/filtered': 'geometry_msgs/msg/TwistStamped',
        '/cmd_vel': 'geometry_msgs/msg/TwistStamped',
        '/ap/cmd_vel': 'geometry_msgs/msg/TwistStamped',
        '/safety/emergency_stop': 'std_msgs/msg/Bool',
        '/perception/detections': 'vision_msgs/msg/Detection2DArray',
        '/lane/error_m': 'std_msgs/msg/Float32',
        '/lane/status': 'std_msgs/msg/String',
        '/mission/manager/status': 'std_msgs/msg/String',
        '/mission/traffic_light/status': 'std_msgs/msg/String',
        '/mission/barrier/status': 'std_msgs/msg/String',
    }

    def write(topic, data, stamp=None):
        writer.write(topic, data, stamp or node.get_clock().now().nanoseconds)
        counts[topic] += 1

    def frame(msg):
        stamp = node.get_clock().now().nanoseconds
        if (msg.encoding != 'bgr8' or msg.step < msg.width*3 or not msg.width or not msg.height
                or len(msg.data) != msg.step*msg.height):
            counts['invalid_image'] += 1
            return
        pixels = np.ndarray((msg.height, msg.width, 3), np.uint8, buffer=msg.data,
                            strides=(msg.step, 3, 1))
        if mode == 'diagnose':
            fmt, options = 'png', [cv2.IMWRITE_PNG_COMPRESSION, 1]
        else:
            fmt, options = 'jpeg', [cv2.IMWRITE_JPEG_QUALITY, 95, cv2.IMWRITE_JPEG_SAMPLING_FACTOR,
                                    cv2.IMWRITE_JPEG_SAMPLING_FACTOR_444]
        ok, data = cv2.imencode('.'+fmt, pixels, options)
        if not ok:
            counts['invalid_image'] += 1
            return
        out = CompressedImage(header=msg.header, format=f'bgr8; {fmt} compressed bgr8')
        out.data.frombytes(data.tobytes())
        write(image, serialize_message(out), stamp)

    try:
        for i, (name, type_name) in enumerate(topics.items()):
            writer.create_topic(bag.TopicMetadata(i, name, type_name, 'cdr'))
            if name == image:
                node.create_subscription(Image, '/camera/image_raw', frame, qos_profile_sensor_data)
            else:
                node.create_subscription(get_message(type_name), name,
                                         lambda raw, key=name: write(key, raw),
                                         qos_profile_sensor_data, raw=True)
        next_check = time.monotonic()
        while not select.select([sys.stdin], [], [], 0)[0]:
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic() >= next_check:
                next_check = time.monotonic()+1
                if shutil.disk_usage(path).free < 1024**3:
                    raise OSError('Запись прекращена: резерв диска 1 ГиБ')
    finally:
        writer.close()
        node.destroy_node()
        rclpy.try_shutdown()
    (path/'summary.json').write_text(json.dumps(counts, indent=2))
    print(f"MCAP: кадров {counts[image]}, сканов {counts['/scan']}, /odom {counts['/odom']}")
    if not counts[image] or not counts['/scan'] or not counts['/odom']:
        raise SystemExit(1)


if __name__ == '__main__':
    record(Path(sys.argv[1]), sys.argv[2])
