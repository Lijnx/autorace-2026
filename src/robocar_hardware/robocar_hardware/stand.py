"""Passive operator guidance before TRACK/PARK. See autorace-team 97c1b6d stand.py."""
from collections import deque
import math
from pathlib import Path
from statistics import median
import time

from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from lane_vision.start import placement
from object_detection.vision.traffic_light_detector import StartLightDetector
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool
import yaml

from .bench import Bench, ns
from .guard import camera_error, odom_error
from .measure import require_hold
from .meter import stationary


def stable(rows, duration):
    if len(rows) < 8*duration or rows[-1].stamp_ns-rows[0].stamp_ns < duration*1e9:
        return False
    first = rows[0]
    return (all(0 < b.stamp_ns-a.stamp_ns <= 350_000_000 for a, b in zip(rows, rows[1:]))
            and all(stationary(r) and math.hypot(r.x_m-first.x_m, r.y_m-first.y_m) < .008
                    and abs(math.remainder(r.yaw_rad-first.yaw_rad, math.tau)) < math.radians(.4)
                    for r in rows))


def align(output, *, no_light=False):
    """Write the measured extrinsic only to this attempt's parameter file."""
    root = Path(get_package_share_directory('robocar_lane'))/'config'
    config = yaml.safe_load(Path('/lane.yaml').read_text())
    params = {}
    for name in ('lane', 'race_robot'):
        params.update(yaml.safe_load((root/f'{name}.yaml').read_text())['lane_follower']['ros__parameters'])
    params.update(config['lane_follower']['ros__parameters'])
    bench = Bench(camera=True)
    try:
        pitch = observe(bench, params, no_light=no_light)
    finally:
        bench.destroy_node()
    config['lane_follower']['ros__parameters']['camera_pitch'] = pitch
    output.write_text(yaml.safe_dump(config))
    print(f'Старт подтверждён. Наклон камеры {math.degrees(pitch):.2f}° ({pitch:.5f} рад).')


def observe(bench, params, *, no_light=False):
    info, emergency = deque(maxlen=1), deque(maxlen=1)
    bench.create_subscription(CameraInfo, '/camera/camera_info', info.append, qos_profile_sensor_data)
    bench.create_subscription(Bool, '/safety/emergency_stop',
                              lambda msg: emergency.append(True) if msg.data else None, 1)
    bridge = CvBridge()
    bench.coast = deque(maxlen=400)
    bench.wait(1.5)
    bench.check_graph()
    bench.confirm_hold(disarmed=True)
    duration = params['stand_s']
    deadline = time.monotonic()+params['stand_timeout_s']
    pitches = []
    report = 0.
    previous = None
    red = None
    while time.monotonic() < deadline:
        bench.wait(.35)
        now = bench.now()
        status = bench.fresh_status()
        if status is None or emergency or '/ap/cmd_vel' in bench.last:
            raise RuntimeError('Проверьте статус Pixhawk, аварийный стоп и выходы')
        require_hold(status)
        image = bench.last.get('/camera/image_raw')
        missing = (camera_error(now, image, bench.cfg)
                   or odom_error(now, bench.last.get('/odom'), bench.cfg))
        if missing == 'stale_odom' and (problem := bench.estimator_failure()):
            raise RuntimeError(problem)
        hint = 'Жду камеру и одометрию.'
        if not missing and info and ns(image.header.stamp) != previous:
            previous = ns(image.header.stamp)
            frame = bridge.imgmsg_to_cv2(image, 'bgr8')
            place = placement(frame, info[0].k, info[0].d, params)
            hint = place.hint() if place else 'Не вижу обе границы и клетки старта. Проверьте положение.'
            if not no_light:
                lamp = StartLightDetector().detect(frame)
                if lamp:
                    red = now if lamp['class_id'] == 0 else None
                if not hint and (red is None or not 0 <= now-red < 1_000_000_000):
                    hint = 'Место верное. Нужен красный сигнал.'
        if hint:
            pitches.clear()
            if time.monotonic() >= report:
                print(hint, flush=True)
                report = time.monotonic()+3
            continue
        if not pitches:
            bench.coast.clear()
            seen = 'старт' if no_light else 'старт и красный'
            print(f'Вижу {seen}. Не трогайте робота {duration:g} с.', flush=True)
        pitches.append(place.pitch)
        if len(bench.coast) < 2:
            continue
        if ns(bench.coast[-1].header.stamp)-ns(bench.coast[0].header.stamp) < duration*1e9:
            continue
        if (stable([bench.row(m) for m in bench.coast], duration)
                and len(pitches) >= duration and max(pitches)-min(pitches) < .025):
            return median(pitches)
        print('Поза или наклон менялись, повторяю проверку.', flush=True)
        pitches.clear()
    raise RuntimeError('Истекло время установки на старт')
