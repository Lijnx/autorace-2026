"""Operator-supervised WRC race. The bench remains the sole command publisher."""
from contextlib import contextmanager
import math
import os
from pathlib import Path
from threading import Event, Thread
import time

import cv2
from lidar_perception.roadworks import blocked, scan_points, scan_quality
from motion_control.motion_control_node import CommandGuard
from object_detection.detector_node import DetectorNode
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from robocar_lane.node import LaneFollower
from std_msgs.msg import Bool

from .bench import Bench
from .guard import age, camera_error, rover_error
from .meter import stationary


WAITING = {
    'invalid_scan': 'некорректный скан C1',
    'stale_scan': 'нет свежих сканов C1',
    'stale_camera': 'нет свежего изображения',
    'camera_covered': 'в кадре мало деталей, проверьте объектив и освещение',
    'incomplete_frame': 'неполный кадр',
    'stale_detector': 'нет свежих данных детектора',
    'lost_lane': 'не вижу полосу',
    'footprint': 'путь занят',
    'recovering': 'проверяю новые сканы',
}


PIVOTS = ('park_survey', 'park_align', 'park_turn', 'park_exit')


def valid_lap_velocity(row, *, reverse=False, pivot=False):
    # The straight bench trial's lateral limit rejects real turns (to_bumps,
    # run-20261225-124207). Bound the full planar speed throughout a lap.
    # In-place turns in both surveys reached -0.044 m/s at zero linear command.
    # Keep the bench turn allowance separate from commanded reverse travel.
    minimum = -.15 if reverse else (-.07 if pivot else -.02)
    return (math.hypot(row.vx_m_s, row.vy_m_s) <= .45
            and row.vx_m_s >= minimum
            and abs(row.wz_rad_s) <= 1.2)


class Track:
    """Exchange immutable, time-stamped decisions with the perception thread."""

    def __init__(self):
        self.allowed = self.latest = None
        self.emergency = False
        self.pause_request = Event()
        self.pause_reason = 'invalid_scan'
        self.red_confirmed = False
        self.aligned = False
        self.wait_reason = None
        self.scan_config = {}
        self.parking_skipped = False
        self.last_reverse = -math.inf
        self.filter_c1_outliers = os.environ.get('ROBOCAR_C1_FILTER') == 'isolated'

    def observe(self, stamp, state, ready, speed, yaw_rate):
        self.latest = stamp, state, ready, speed, yaw_rate

    def decision(self, bench):
        if self.emergency:
            raise RuntimeError('emergency_stop')
        decision = self.latest
        if decision is None or not -.04 <= bench.now()*1e-9 - decision[0] <= .25:
            raise RuntimeError('stale_mission')
        return decision

    def points(self, bench):
        return scan_points(bench.last['/scan'], {
            **self.scan_config, 'laser_x': bench.cfg['turn']['laser_x_m'],
            'laser_yaw': bench.cfg['laser_yaw_rad'], 'filter_c1_outliers': self.filter_c1_outliers})

    def clear(self, bench):
        leaving = self.latest and self.latest[1] == 'park_hold'
        if leaving and self.rear_blind(bench):
            return False
        pts = self.points(bench)
        speed = -self.scan_config['parking_speed'] if leaving else 0.
        return pts is not None and not blocked(pts, speed, 0., 0., lap=True)

    def rear_blind(self, bench):
        params = dict(self.scan_config, laser_yaw=bench.cfg['laser_yaw_rad'],
                      filter_c1_outliers=self.filter_c1_outliers)
        return bool(scan_quality(bench.last['/scan'], params, reverse=True)[0])

    def wait_green(self, bench, check):
        no_light = self.scan_config.get('no_light')
        message = 'Проверка старта без светофора.' if no_light else 'Ожидание красного сигнала.'
        print(f'Hold/Disarmed. {message}', flush=True)
        deadline = time.monotonic() + self.scan_config.get('traffic_timeout', 300.)
        announced = False
        report_at = time.monotonic() + .5
        while time.monotonic() < deadline:
            pending = check()
            stamp, state, ready, v, w = self.decision(bench)
            if v or w or (state != 'wait_green' and (state not in WAITING or ready)):
                raise RuntimeError(state)
            reason = pending or (state if state != 'wait_green' else self.wait_reason)
            if not reason and (len(set(bench.camera_times[-3:])) < 3
                               or len(set(bench.scan_times[-3:])) < 3):
                reason = 'recovering'
            if not reason and not self.clear(bench):
                reason = 'invalid_scan' if self.points(bench) is None else 'footprint'
            if reason:
                if time.monotonic() >= report_at:
                    detail = ''
                    if reason == 'invalid_scan' and '/scan' in bench.last:
                        cause, share, gap = scan_quality(bench.last['/scan'], self.scan_config)
                        detail = (f' ({cause or "новый скан уже принят"}, '
                                  f'пригодно {share:.1%}, пропуск {math.degrees(gap):.1f}°)')
                    print(f'Hold/Disarmed: {WAITING[reason]}{detail}. Жду восстановления.', flush=True)
                    report_at = time.monotonic()+5.
                rclpy.spin_once(bench, timeout_sec=.04)
                continue
            if not no_light and not announced and self.red_confirmed:
                print('Красный подтверждён. Ожидание зелёного сигнала.', flush=True)
                announced = True
            if ready:
                self.start = stamp
                return
            rclpy.spin_once(bench, timeout_sec=.04)
        raise RuntimeError('traffic_timeout')

    def confirm_green(self, bench):
        _, state, ready, _, _ = self.decision(bench)
        if state != 'wait_green' or not ready:
            reason = state if state != 'wait_green' else self.wait_reason or 'green_unconfirmed'
            raise RuntimeError(f'green_lost_before_arm: {reason}')

    def check_release(self, bench, phase, ready):
        if not ready():
            reason = 'not_ready'
            if phase == 'wait_green':
                reason = self.wait_reason or 'green_unconfirmed'
            raise RuntimeError(f'release_lost: {phase}: {reason}')
        if not self.clear(bench):
            reason = 'invalid_scan' if self.points(bench) is None else 'path_blocked'
            raise RuntimeError(f'release_lost: {phase}: {reason}')

    def drive(self, bench, publisher, select_mode, action):
        # A zero ends a Guided session. Only resume after a verified Hold.
        stops = ('brake_hold',) if action == 'test-start' else ('brake_hold', 'gate_wait', 'done')
        if action == 'test-track' and self.scan_config.get('parking'):
            stops = ('brake_hold', 'park_select', 'park_hold', 'gate_wait', 'done')
        if self.scan_config.get('no_gate'):
            stops = tuple(stop for stop in stops if stop != 'gate_wait')
        previous = 'wait_green'
        self.anchor = None
        index = 0
        while index < len(stops):
            expected = stops[index]
            def ready():
                _, state, can_release, _, _ = self.decision(bench)
                if state != previous:
                    raise RuntimeError(f'В ожидании {previous}: {state}')
                return can_release

            if previous != 'wait_green':
                bench.last.pop('/ap/cmd_vel')
                bench.received.pop('/ap/cmd_vel')
                bench.forwarded = False
                if previous == 'sensor_pause':
                    self.wait_sensors(bench, publisher, ready)
                bench.resume(publisher, select_mode, ready=ready, timeout=60.)
            self.check_release(bench, previous, ready)
            with bench.enabled(publisher):
                bench.floor_at_rest()
                self.check_release(bench, previous, ready)
                bench.rest = bench.pause_mode = None
                self.allowed = previous
                try:
                    result = self.segment(bench, publisher, previous, expected)
                finally:
                    self.allowed = None
            feedback = bench.last.get('/ap/cmd_vel')
            if (not bench.forwarded or feedback is None or feedback.twist.linear.x != 0
                    or feedback.twist.angular.z != 0):
                raise RuntimeError('missing_stop_feedback')
            # With missing odometry we already have zero feedback and Hold.
            # wait_sensors monitors Hold and requires fresh stationary odometry
            # before resume. Never infer rest from the last stale velocity.
            if result != 'sensor_pause' and not bench.wait(
                    .6, lambda: stationary(bench.row(bench.last['/odom']))
                    and 0 <= age(bench.now(), bench.last['/odom']) <= .35):
                raise RuntimeError('stop_unconfirmed')
            previous = result
            if expected == 'park_hold' and self.parking_skipped and result == stops[index+1]:
                index += 2
                self.anchor = None
                continue
            if result == expected:
                index += 1
                self.anchor = None

    def wait_sensors(self, bench, publisher, ready):
        # No Guided request, fresh Arm or command while the data are missing.
        while True:
            status = bench.fresh_status()
            if (status is None or status.mode != 4 or status.vehicle_type != 1
                    or not status.armed or not status.flying or status.failsafe):
                raise RuntimeError('hold_lost')
            bench.check_graph(publisher)
            bench.floor_graph()
            self.check_progress()
            problem = bench.estimator_failure()
            if problem:
                raise RuntimeError(problem)
            if (ready() and self.clear(bench) and
                    0 <= age(bench.now(), bench.last['/odom']) <= .35 and
                    stationary(bench.row(bench.last['/odom']))):
                bench.floor_at_rest()
                return
            rclpy.spin_once(bench, timeout_sec=.04)

    def check_progress(self):
        if time.monotonic()-self.last_progress > self.scan_config.get('no_progress_s', 25.):
            raise RuntimeError('no_progress')

    def segment(self, bench, publisher, previous, expected):
        parking = self.scan_config.get('parking', False)
        guard = CommandGuard(.25, .04, .30, parking=parking)
        started = time.monotonic()
        last_send = None
        if self.anchor is None:
            self.last_progress = started
        while True:
            now = time.monotonic()
            send = last_send is None or now-last_send >= .05
            if send:
                bench.check_graph(publisher)
                bench.floor_graph()
            stamp, state, _, v, w = self.decision(bench)
            now = time.monotonic()
            if stamp-self.start > self.scan_config.get('max_duration_s', 600.):
                raise RuntimeError('race_timeout')
            after_parking = 'done' if self.scan_config.get('no_gate') else 'gate_wait'
            skipped = expected == 'park_hold' and self.parking_skipped and state == after_parking
            if (state in (expected, 'sensor_pause') or skipped) and v == w == 0 and guard.started:
                return state
            turning = parking and state in PIVOTS
            if not v and not (turning and w):
                # The acceleration ramp starts at t=0. Do not send this
                # initial sample: runtime interprets a zero as a Hold request.
                ramp_start = previous == 'wait_green' and state == 'accelerate'
                if not guard.started and (state == previous or ramp_start) and now-started < .25:
                    rclpy.spin_once(bench, timeout_sec=.01)
                    continue
                raise RuntimeError(f'Защитный останов: {state}')
            guard.update(stamp, v, w, bench.now()*1e-9)
            speed, rate, result = guard.output(bench.now()*1e-9)
            if result != 'RAW_CMD':
                raise RuntimeError(result)
            if (speed < 0) != (state == 'park_reverse'):
                raise RuntimeError('invalid_drive_direction')
            self.allowed = None
            row = self.check_motion(bench, speed, rate, started, state)
            if row is None:
                if last_send is None:
                    raise RuntimeError('invalid_scan_before_motion')
                self.pause_request.set()
                return 'sensor_pause'
            if self.anchor is None or math.hypot(row.x_m-self.anchor.x_m, row.y_m-self.anchor.y_m) >= .02:
                self.anchor, self.last_progress = row, now
            self.check_progress()
            if send:
                elapsed = time.monotonic() - (last_send if last_send is not None else started)
                if elapsed > .25 or guard.output(bench.now()*1e-9)[2] != 'RAW_CMD':
                    raise RuntimeError(f'command_gap: {elapsed:.3f} s')
                last_send = time.monotonic()
                bench.send(publisher, speed, rate)
                if speed < 0:
                    self.last_reverse = last_send
            rclpy.spin_once(bench, timeout_sec=.01)

    def check_motion(self, bench, speed, rate, started, state):
        status = bench.fresh_status()
        if status is None or rover_error(status):
            raise RuntimeError('guided_lost')
        scan, odom = bench.last['/scan'], bench.last['/odom']
        now = bench.now()
        camera = bench.last['/camera/image_raw']
        if (scan.header.frame_id != 'laser_frame' or odom.header.frame_id != 'odom'
                or odom.child_frame_id != 'base_footprint'
                or min(age(now, m) for m in (scan, odom, camera)) < 0
                or camera_error(now, camera, bench.cfg) == 'invalid_camera'):
            raise RuntimeError('invalid_track_sensors')
        for topic, sensor, max_age, silence in (('/scan', 'scan', .40, .55), ('/odom', 'odom', .35, .50),
                                                ('/camera/image_raw', 'camera', .40, .70)):
            if age(now, bench.last[topic]) > max_age or time.monotonic()-bench.received[topic] > silence:
                self.pause_reason = 'stale_'+sensor
                return None
        row = bench.row(odom)
        # A filtered velocity and runtime ramp can outlast the final reverse command.
        reverse = state == 'park_reverse' or (
            state == 'park_exit' and time.monotonic()-self.last_reverse < .6)
        turning = self.scan_config.get('parking') and state in PIVOTS and speed == 0.
        if (not valid_lap_velocity(row, reverse=reverse, pivot=turning)
                or (state == 'park_reverse' and row.vx_m_s > .02)):
            raise RuntimeError('abnormal_velocity')
        # Independent check on the latest scan, also during the slalom.
        points = self.points(bench)
        if points is None or (state in ('park_reverse', 'park_exit') and self.rear_blind(bench)):
            self.pause_reason = 'invalid_scan'
            reason, share, gap = scan_quality(scan, self.scan_config, reverse=state in (
                'park_reverse', 'park_exit'))
            print(f'C1: {reason}, usable={share:.1%}, blind={math.degrees(gap):.1f}°', flush=True)
            return None
        if blocked(points, speed, rate, 0., lap=True, slalom=state == 'roadworks'):
            raise RuntimeError('track_footprint')
        feedback = bench.last.get('/ap/cmd_vel')
        if time.monotonic()-bench.received.get('/ap/cmd_vel', started) > .35:
            raise RuntimeError('missing_drive_feedback')
        if feedback is not None:
            v, w = feedback.twist.linear.x, feedback.twist.angular.z
            pivot = self.scan_config.get('parking') and state.startswith('park_') and v == 0 and w != 0
            forward = 0 < v <= .30 and not reverse
            if not ((forward or pivot or (reverse and -.10 <= v < 0)) and abs(w) <= .30):
                raise RuntimeError('unexpected_drive_feedback')
        return row


@contextmanager
def perception(bench: Bench, params=Path('/lane.yaml'), *, parking=False,
               no_light=False, no_gate=False):
    if not params.is_file():
        raise RuntimeError('Нужна калибровка полосы /lane.yaml')
    if bench.count_publishers('/perception/detections') or bench.count_publishers('/cmd_vel'):
        raise RuntimeError('Посторонний издатель детекций или команд')
    cv2.setNumThreads(1)
    track = Track()
    lane = LaneFollower(supervisor=track, cli_args=['--ros-args', '--params-file', str(params)],
                         parameter_overrides=[Parameter('race', value=True),
                                              Parameter('parking', value=parking)])
    # Only the operator's current command can omit a station, never a saved calibration.
    lane.race.p.update(no_light=no_light, no_gate=no_gate)
    track.scan_config = lane.race.p.copy()
    if track.scan_config['parking'] != parking:
        lane.destroy_node()
        raise RuntimeError('Профиль парковки не совпадает с подтверждением')
    if track.filter_c1_outliers or track.scan_config.get('filter_c1_outliers'):
        track.filter_c1_outliers = True
        track.scan_config['filter_c1_outliers'] = True
        lane.race.p['filter_c1_outliers'] = True
        print('C1: дальности 0 < r < 50 мм учитываются как пропуски.', flush=True)
    detector = DetectorNode(physical_start=True)
    if detector.get_parameter('use_sim_time').value:
        raise RuntimeError('Требуются часы робота')
    def emergency(msg):
        if msg.data:
            track.emergency = True
    lane.create_subscription(Bool, '/safety/emergency_stop', emergency, 1)
    # A slow frame in object detection must not delay the command timer.
    workers = []
    for node in (lane, detector):
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        worker = Thread(target=executor.spin, daemon=True)
        worker.start()
        workers.append((executor, worker))
    try:
        yield track
    finally:
        for executor, worker in workers:
            executor.shutdown()
            worker.join(timeout=2.)
        lane.destroy_node()
        detector.destroy_node()
