"""Operator-supervised WRC race. The bench remains the sole command publisher."""
from contextlib import contextmanager
import math
import os
from pathlib import Path
from threading import Thread
import time

import cv2
from lidar_perception.roadworks import blocked, scan_points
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


class Track:
    """Exchange immutable, time-stamped decisions with the perception thread."""

    def __init__(self):
        self.allowed = self.latest = None
        self.emergency = False
        self.filter_c1_outliers = os.environ.get('ROBOCAR_C1_FILTER') == 'isolated'

    def observe(self, stamp, state, ready, speed, yaw_rate):
        self.latest = stamp, state, ready, speed, yaw_rate

    def decision(self, bench):
        if self.emergency:
            raise RuntimeError('emergency_stop')
        decision = self.latest
        if decision is None or not 0 <= bench.now()*1e-9 - decision[0] <= .15:
            raise RuntimeError('stale_mission')
        return decision

    def wait_green(self, bench, check):
        print('Hold/Disarmed. Ожидание зелёного сигнала.', flush=True)
        deadline = time.monotonic() + 120.
        while time.monotonic() < deadline:
            check()
            stamp, state, ready, v, w = self.decision(bench)
            # Only before reservation/Guided/Arm, with the independent floor
            # checks still running. A bad scan during motion remains terminal.
            if state == 'invalid_scan' and not ready and v == w == 0:
                rclpy.spin_once(bench, timeout_sec=.04)
                continue
            if state != 'wait_green':
                raise RuntimeError(state)
            if ready:
                self.start = stamp
                return
            rclpy.spin_once(bench, timeout_sec=.04)
        raise RuntimeError('traffic_timeout')

    def confirm_green(self, bench):
        _, state, ready, _, _ = self.decision(bench)
        if state != 'wait_green' or not ready:
            raise RuntimeError('green_lost_before_arm')

    def drive(self, bench, publisher, select_mode, action):
        # A zero ends a Guided session. Only these ordered pauses may resume.
        stops = ('brake_hold',) if action == 'test-start' else ('brake_hold', 'gate_wait', 'done')
        previous = 'wait_green'
        for expected in stops:
            def ready():
                _, state, can_release, _, _ = self.decision(bench)
                if state != previous:
                    raise RuntimeError(f'В ожидании {previous}: {state}')
                return can_release

            if previous != 'wait_green':
                bench.last.pop('/ap/cmd_vel')
                bench.received.pop('/ap/cmd_vel')
                bench.forwarded = False
                bench.resume(publisher, select_mode, ready=ready, timeout=60.)
            if not ready():
                raise RuntimeError('release_lost')
            with bench.enabled(publisher):
                bench.floor_at_rest()
                if not ready():
                    raise RuntimeError('release_lost')
                bench.rest = bench.pause_mode = None
                self.allowed = previous
                try:
                    self.segment(bench, publisher, previous, expected)
                finally:
                    self.allowed = None
            feedback = bench.last.get('/ap/cmd_vel')
            if (not bench.forwarded or feedback is None or feedback.twist.linear.x != 0
                    or feedback.twist.angular.z != 0):
                raise RuntimeError('missing_stop_feedback')
            if not bench.wait(.6, lambda: stationary(bench.row(bench.last['/odom']))):
                raise RuntimeError('stop_unconfirmed')
            previous = expected

    def segment(self, bench, publisher, previous, expected):
        guard = CommandGuard(.15, 0.)
        started = time.monotonic()
        last_send = None
        last_progress = started
        anchor = None
        while True:
            now = time.monotonic()
            send = last_send is None or now-last_send >= .05
            if send:
                bench.check_graph(publisher)
                bench.floor_graph()
            stamp, state, _, v, w = self.decision(bench)
            now = time.monotonic()
            if stamp-self.start > 240 or (expected == 'brake_hold' and now-started > 38):
                raise RuntimeError('track_timeout')
            if state == expected and v == w == 0 and guard.started:
                return
            if not v:
                # The acceleration ramp starts at t=0. Do not send this
                # initial sample: runtime interprets a zero as a Hold request.
                ramp_start = previous == 'wait_green' and state == 'accelerate'
                if not guard.started and (state == previous or ramp_start) and now-started < .15:
                    rclpy.spin_once(bench, timeout_sec=.01)
                    continue
                raise RuntimeError(f'Защитный останов: {state}')
            guard.update(stamp, v, w, bench.now()*1e-9)
            speed, rate, result = guard.output(bench.now()*1e-9)
            if result != 'RAW_CMD' or speed <= 0:
                raise RuntimeError(result)
            row = self.check_motion(bench, speed, rate, started)
            if anchor is None or math.hypot(row.x_m-anchor.x_m, row.y_m-anchor.y_m) >= .02:
                anchor, last_progress = row, now
            elif now-last_progress > 2.:
                raise RuntimeError('no_progress')
            if send:
                elapsed = time.monotonic() - (last_send if last_send is not None else started)
                if elapsed > .15 or guard.output(bench.now()*1e-9)[2] != 'RAW_CMD':
                    raise RuntimeError(f'command_gap: {elapsed:.3f} s')
                last_send = time.monotonic()
                bench.send(publisher, speed, rate)
            rclpy.spin_once(bench, timeout_sec=.01)

    def check_motion(self, bench, speed, rate, started):
        status = bench.fresh_status()
        if status is None or rover_error(status):
            raise RuntimeError('guided_lost')
        scan, odom = bench.last['/scan'], bench.last['/odom']
        now = bench.now()
        if (scan.header.frame_id != 'laser_frame' or not 0 <= age(now, scan) <= .35
                or odom.header.frame_id != 'odom' or odom.child_frame_id != 'base_footprint'
                or not 0 <= age(now, odom) <= .30
                or camera_error(now, bench.last.get('/camera/image_raw'), bench.cfg)):
            raise RuntimeError('invalid_track_sensors')
        row = bench.row(odom)
        if (math.hypot(row.vx_m_s, row.vy_m_s) > .15 or abs(row.vy_m_s) > .04
                or row.vx_m_s < -.02 or abs(row.wz_rad_s) > .55):
            raise RuntimeError('abnormal_velocity')
        # Independent check on the latest scan, also during the slalom.
        points = scan_points(scan, {'laser_x': bench.cfg['turn']['laser_x_m'],
                                    'laser_yaw': bench.cfg['laser_yaw_rad'],
                                    'filter_c1_outliers': self.filter_c1_outliers})
        if points is None or blocked(points, speed, rate, .021):
            raise RuntimeError('track_footprint')
        feedback = bench.last.get('/ap/cmd_vel')
        if time.monotonic()-bench.received.get('/ap/cmd_vel', started) > .35:
            raise RuntimeError('missing_drive_feedback')
        if feedback is not None and not (0 < feedback.twist.linear.x <= .10
                                         and abs(feedback.twist.angular.z) <= .30):
            raise RuntimeError('unexpected_drive_feedback')
        return row


@contextmanager
def perception(bench: Bench, params=Path('/lane.yaml')):
    if not params.is_file():
        raise RuntimeError('Нужна калибровка полосы /lane.yaml')
    if bench.count_publishers('/perception/detections') or bench.count_publishers('/cmd_vel'):
        raise RuntimeError('Посторонний издатель детекций или команд')
    cv2.setNumThreads(1)
    track = Track()
    lane = LaneFollower(supervisor=track, cli_args=['--ros-args', '--params-file', str(params)],
                        parameter_overrides=[Parameter('race', value=True)])
    if track.filter_c1_outliers:
        lane.race.p['filter_c1_outliers'] = True
        print('C1: фильтрация одиночных выбросов ниже range_min активна.', flush=True)
    detector = DetectorNode()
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
