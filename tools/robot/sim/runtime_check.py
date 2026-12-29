"""Test the real runtime in isolation with synthetic AP, C1 and camera data."""
import math
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Thread
import time
from unittest.mock import patch

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TwistStamped
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as sensor
from rcl_interfaces.srv import GetParameters
from robocar_hardware.bench import Bench
from robocar_hardware.meter import TARGETS, TRIALS, legs
from robocar_runtime.runtime import Runtime
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_srvs.srv import Trigger


class Model(Node):
    """Use a simple integral of the AP commands for feedback, without physics."""
    def __init__(self, cfg, scenario):
        super().__init__('ap', start_parameter_services=False)
        self.profile = dict(cfg['profile'], DDS_DOMAIN_ID=self.context.get_domain_id())
        self.scenario = scenario
        self.wheels = scenario.startswith('wheels')
        self.floor = scenario.startswith('floor_')
        self.mode = 4 if self.wheels or self.floor else 15
        self.armed = self.mode == 15
        self.arm_requests = []
        if self.wheels or self.floor:
            self.profile.update(cfg['wheel_checks'])
            self.profile.update(cfg['wheel_profile'])
            if self.floor:
                self.profile.update(cfg['floor_checks'])
            self.profile['STAT_BOOTCNT'] = 85
            if scenario in ('wheels_bad_profile', 'floor_bad_profile'):
                self.profile['WRC2_RATE_I'] = 2.
        self.holds = 0
        self.hold_transitions = 0
        self.commands = []
        self.motion = []
        self.yaw = self.rate = self.x = self.y = 0.
        self.hold_start = None
        self.guided_count = 0
        self.speed = self.distance = 0.
        self.last = time.monotonic()
        self.clock_out = self.create_publisher(Time, '/ap/time', sensor)
        self.states = self.create_publisher(Status, '/ap/status', sensor)
        self.pose = self.create_publisher(PoseStamped, '/ap/pose/filtered', sensor)
        self.twist = self.create_publisher(TwistStamped, '/ap/twist/filtered', sensor)
        self.lidar = self.create_publisher(LaserScan, '/scan', sensor)
        self.image = self.create_publisher(Image, '/camera/image_raw', sensor)
        self.create_subscription(TwistStamped, '/ap/cmd_vel', self.command, sensor)
        self.frame = Image(width=640, height=480, encoding='bgr8', step=1920)
        self.frame.header.frame_id = 'camera_optical_frame'
        self.frame.data = bytes(self.frame.step * self.frame.height)
        if scenario.startswith('floor_track'):
            import cv2
            self.profile.update(cfg['track_profile'])
            self.green_at = time.monotonic() + 6.
            red = cv2.imread('/ws/src/images/traffic_light_red.png')
            red = cv2.resize(red, (640, 480), interpolation=cv2.INTER_AREA)
            if scenario.startswith('floor_track_race'):
                # The signal fixture starts beyond the strip. Add the two
                # chequered rows seen from the alignment position for the CLI.
                for i in range(-6, 6):
                    u, v = 320+58*i, 295+26*(i % 2)
                    cv2.rectangle(red, (u, v), (u+56, v+24), (242, 242, 242), -1)
            if scenario == 'floor_track_race_flags':
                red[150:205, 175:225] = 60  # Remove the signal from the start fixture.
            self.red = red.tobytes()
            image = cv2.imread('/ws/src/images/traffic_light_green.png')
            self.green = cv2.resize(image, (640, 480), interpolation=cv2.INTER_AREA).tobytes()
            if scenario == 'floor_track_race_flags':
                self.green = self.red
            self.blank = bytes(len(self.green))
            self.no_lane = self.green[:120*1920] + self.blank[120*1920:]
            if scenario == 'floor_track_glitches':
                self.green_at = time.monotonic()+9.
            self.calibration = CameraInfo(width=640, height=480,
                                          k=[203.86246, 0., 320., 0., 203.86248, 240., 0., 0., 1.])
            self.camera_info = self.create_publisher(CameraInfo, '/camera/camera_info', sensor)
        self.scan = LaserScan(angle_min=-math.pi, angle_increment=math.pi/360,
                              range_min=0.05, range_max=12., ranges=[2.]*720)
        self.scan.header.frame_id = 'laser_frame'
        self.create_service(ModeSwitch, '/ap/mode_switch', self.hold)
        self.create_service(ArmMotors, '/ap/arm_motors', self.arm)
        self.create_service(Trigger, '/ap/prearm_check', self.prearm)
        self.create_service(GetParameters, '/ap/get_parameters', self.params)
        self.create_timer(0.2, self.status)
        self.create_timer(0.1, self.sensors)
        self.create_timer(1/15, self.camera)

    def now(self):
        return self.get_clock().now().to_msg()

    def status(self):
        safety = self.fault('floor_track_safety')
        state = Status(vehicle_type=1, mode=self.mode, armed=self.armed, flying=self.armed and not safety)
        state.header.stamp = self.now()
        self.clock_out.publish(state.header.stamp)
        if self.fault('floor_track_status') and not self.holds:
            return
        self.states.publish(state)

    def params(self, request, response):
        if self.scenario == 'floor_track_reboot' and list(request.names) == ['STAT_BOOTCNT']:
            self.profile['STAT_BOOTCNT'] += 1
        response.values = [Parameter(k, value=self.profile[k]).get_parameter_value()
                           for k in request.names]
        return response

    def prearm(self, request, response):
        response.success = self.scenario not in ('wheels_prearm', 'floor_prearm')
        response.message = 'prearm'
        return response

    def arm(self, request, response):
        self.arm_requests.append(request.arm)
        if not request.arm and not self.armed:
            response.result = False
            return response
        if request.arm and self.scenario == 'wheels_arm_denied':
            response.result = False
            return response
        self.armed = request.arm
        response.result = True
        return response

    def hold(self, request, response):
        assert self.scenario not in ('wheels_used_boot', 'wheels_wrong_boot')
        assert request.mode == 4 or ((self.wheels or self.floor or self.scenario == 'resume')
                                     and request.mode == 15)
        self.holds += int(request.mode == 4)
        if request.mode == 4 and self.mode != 4:
            self.hold_start = time.monotonic()
        if request.mode == 15:
            self.guided_count += 1
            if self.scenario == 'floor_resume_denied' and self.guided_count == 2:
                response.status = False
                return response
        self.hold_transitions += int(request.mode == 4 and self.mode != 4)
        self.mode = response.curr_mode = request.mode
        response.status = True
        return response

    def command(self, msg):
        cap = .30 if self.scenario.startswith('floor_track') else .10
        low = -.10 if self.scenario.startswith('floor_track_park') else 0.
        assert low <= msg.twist.linear.x <= cap and abs(msg.twist.angular.z) <= .30
        if not self.scenario.startswith('floor_track'):
            assert not (msg.twist.angular.z and msg.twist.linear.x)
        self.integrate()
        self.commands.append(msg.twist.linear.x)
        self.rate = msg.twist.angular.z
        self.motion.append((time.monotonic(), self.commands[-1], self.rate))
        stalled = self.scenario in ('floor_drive_timeout', 'floor_track_stalled') or (
            self.scenario == 'floor_delayed' and len(self.commands) <= 17)
        self.speed = 0. if stalled else msg.twist.linear.x
        if self.scenario in ('wheels_usb_disarm', 'floor_track_disarm') and len(self.commands) == 6:
            self.armed = False
            self.speed = 0.
            self.status()

    def fault(self, name):
        return self.scenario == name and len(self.commands) >= 5

    def integrate(self):
        now = time.monotonic()
        self.distance += self.speed * (now-self.last)
        self.x += self.speed * math.cos(self.yaw) * (now-self.last)
        self.y += self.speed * math.sin(self.yaw) * (now-self.last)
        self.yaw += self.rate * (now-self.last)
        self.last = now

    def sensors(self):
        self.integrate()
        paused = (self.hold_start and self.mode == 4 and self.armed
                  and time.monotonic()-self.hold_start > 1.)
        if paused and self.scenario == 'floor_resume_disarm':
            self.armed = False
            self.status()
        if paused and self.scenario == 'floor_resume_obstacle':
            self.scan.ranges[0] = .45
        if self.fault('floor_turn_obstacle'):
            self.scan.ranges[360] = .15  # behind lidar, in the swept disk
        drop_scan = self.fault('floor_track_recover_scan') and not self.holds
        if self.scenario == 'floor_track_glitches' and 2.5 < self.green_at-time.monotonic() < 3.4:
            drop_scan = True
        if not drop_scan and not any(self.fault(k) for k in (
                'stale_scan', 'wheels_stale_scan', 'floor_stale_scan', 'floor_track_scan')):
            self.scan.header.stamp = self.now()
            if self.wheels:
                self.scan.ranges[0] = 0.12
            if self.fault('obstacle') or self.fault('forward_clearance'):
                self.scan.ranges[0] = 0.4
            if self.fault('forward_obstacle'):
                self.scan.ranges[0] = 0.23
            if self.fault('forward_side') or self.fault('short_side'):
                self.scan.ranges[-80] = 0.5245
            if self.scenario == 'floor_blocked' or self.fault('floor_obstacle'):
                self.scan.ranges[0] = .52
            if self.fault('floor_corner'):
                self.scan.ranges[270] = .17
            if self.scenario in ('floor_track_c1', 'floor_track_c1_noise'):
                # Boot 121: several groups per revolution, including four
                # consecutive short returns. Leave bin 0 for a real obstacle.
                for i in (204, 205, 221, 222, 527, 528, 716, 717, 718, 719):
                    self.scan.ranges[i] = .00675
            if self.scenario == 'floor_track_park_obstacle' and self.speed < -.035:
                self.scan.ranges[360] = .12  # 25 cm behind the axle
            if self.scenario == 'floor_track_recover':
                # A continuous 60 degree blind arc across the front still stops motion.
                for i in range(-60, 60):
                    self.scan.ranges[i] = .00475 if len(self.commands) >= 12 and not self.holds else 2.
            if (self.fault('floor_track_obstacle') or self.fault('floor_track_c1')
                    or self.fault('floor_track_race') or self.fault('floor_track_race_parking')
                    or self.fault('floor_track_race_flags')):
                self.scan.ranges[0] = .24
            self.lidar.publish(self.scan)
        if any(self.fault(k) for k in ('stale_odom', 'wheels_stale_odom', 'floor_stale_odom',
                                       'floor_track_odom')):
            return
        if self.fault('floor_track_recover_odom') and self.guided_count == 1 and (
                not self.hold_start or time.monotonic()-self.hold_start < .85):
            return
        p, t = PoseStamped(), TwistStamped()
        # APClock maps pose stamps by the least delayed /ap/time packet.
        # A zero-latency synthetic pose can then arrive before its mapped
        # stamp. Model the lower end of the /odom ages on boot 116 (22–52 ms).
        p.header.stamp = (self.get_clock().now() - Duration(nanoseconds=22_000_000)).to_msg()
        p.header.frame_id = 'base_link'
        t.header = p.header
        p.pose.position.x = self.x
        if paused and self.scenario == 'floor_resume_drift':
            p.pose.position.x += .007
        p.pose.position.y = self.y
        p.pose.orientation.w = math.cos(self.yaw/2)
        p.pose.orientation.z = math.sin(self.yaw/2)
        # AP velocities are ENU. Runtime rotates them into base_footprint.
        t.twist.linear.x = self.speed*math.cos(self.yaw)
        t.twist.linear.y = self.speed*math.sin(self.yaw)
        t.twist.angular.z = self.rate
        if self.scenario == 'floor_track_race' and not self.commands and time.monotonic() >= self.green_at:
            # Boot 127: velocity estimate at a stationary start, before any command.
            t.twist.linear.x = .0050807
        if self.fault('abnormal_velocity') or self.fault('wheels_abnormal_velocity'):
            t.twist.linear.y = -21.91  # previously observed on the stationary stand
        if self.scenario == 'floor_false_rest' or self.fault('floor_abnormal_velocity'):
            t.twist.linear.x = -24.52469  # boot 98, 26 Dec
        if self.fault('floor_track_overspeed'):
            t.twist.linear.x = .451
        self.pose.publish(p)
        self.twist.publish(t)

    def camera(self):
        if self.fault('floor_track_camera') or (self.fault('floor_track_recover_camera') and not self.holds):
            return
        if not self.fault('stale_camera') and not self.fault('floor_stale_camera'):
            self.frame.header.stamp = self.now()
            if hasattr(self, 'calibration'):
                self.frame.data = self.red if time.monotonic() < self.green_at else self.green
                if self.scenario == 'floor_track_glitches':
                    remaining = self.green_at-time.monotonic()
                    if 4. < remaining < 5.:
                        return
                    if 1. < remaining < 2. or len(self.commands) == 10:
                        self.frame.data = self.blank
                    if 15 <= len(self.commands) <= 16:
                        self.frame.data = self.no_lane
                if self.fault('floor_track_lane') and not self.holds:
                    self.frame.data = self.no_lane
                if self.fault('floor_track_covered') and not self.holds:
                    self.frame.data = self.blank
                if self.scenario == 'floor_track_offcourse':
                    # A detailed picture, even with a light, cannot replace a lane.
                    self.frame.data = self.no_lane
                self.calibration.header = self.frame.header
                self.camera_info.publish(self.calibration)
            self.image.publish(self.frame)


def check_resume(bench, model):
    """Reproduce a planned stop and explicit restart, inside the simulator only."""
    bench.wait(2.)
    bench.check_inputs()
    publisher = bench.create_publisher(TwistStamped, '/cmd_vel', 1)
    assert bench.wait(1., lambda: publisher.get_subscription_count() > 0)
    mode = bench.create_client(ModeSwitch, '/ap/mode_switch')
    for session in range(2):
        bench.request(bench.ready, Trigger.Request())
        bench.check_inputs(publisher)
        first = len(model.commands)
        bench.pulse(publisher)
        bench.wait(.4)
        commands = model.commands[first:]
        assert len(commands) >= 9 and commands[-1] == 0 and min(commands[:-1]) > 0
        assert model.armed and model.mode == 4 and model.holds == session + 1
        if session == 0:
            stopped = len(model.commands)
            # A positive command in Hold must not start a new session.
            bench.send(publisher, .1)
            bench.wait(.5)
            assert model.mode == 4 and len(model.commands) == stopped
            result = bench.request(mode, ModeSwitch.Request(mode=15))
            assert result.status and result.curr_mode == 15
            assert bench.wait(1., lambda: (s := bench.fresh_status()) is not None
                              and s.mode == 15 and s.armed and s.flying and not s.failsafe)
            # Guided alone must not replay the old command, either.
            bench.wait(.4)
            assert len(model.commands) == stopped
    assert model.arm_requests == []
    print(f'resume: commands={len(model.commands)}, holds={model.holds}, no Arm calls')


def check_race_cli(bench, model):
    """Run both passive CLI stages, then allow one launch in an isolated PTY."""
    import json

    attempts = Path('/wrc-attempts')
    assert not list(attempts.iterdir())
    base = [sys.executable, '-Bu', '-m', 'robocar_hardware.race']
    domain = str(bench.domain)
    boot = subprocess.check_output(base+['ekf', domain], text=True, timeout=16).strip()
    assert boot == '85'
    subprocess.run(base+['odom', domain, '--boot', boot], check=True, timeout=20)
    assert not model.commands and not model.arm_requests and not model.guided_count
    assert not list(attempts.iterdir()) and not bench.count_publishers('/cmd_vel')
    root = Path('/runs')
    existing = set(root.iterdir()) if root.is_dir() else set()
    if model.scenario == 'floor_track_diagnose':
        assert root.is_dir()
        subprocess.run(base+['diagnose-start', domain], check=True, timeout=32)
        assert not model.commands and not model.arm_requests and not model.guided_count
        assert not list(attempts.iterdir()) and not bench.count_publishers('/cmd_vel')
        run, = set(root.iterdir()) - existing
        counts = json.loads((run/'summary.json').read_text())
        assert not counts.get('/cmd_vel') and not counts.get('/ap/cmd_vel')
        assert counts['/camera/image_raw/compressed'] >= 150 and counts['/scan'] >= 100
        assert (run/'result.txt').read_text().strip() == 'completed'
        return
    model.green_at = time.monotonic()+21
    parking = model.scenario == 'floor_track_race_parking'
    args = base+['race', domain]+(['--parking'] if parking else [])
    flags = model.scenario == 'floor_track_race_flags'
    if flags:
        args += ['--no-light', '--no-gate']
    result = subprocess.run(['script', '-qec', ' '.join(args), '/dev/null'],
                            input='PARK\n' if parking else 'TRACK\n',
                            stdout=subprocess.PIPE, text=True, timeout=45)
    print(result.stdout)
    assert result.returncode == 1 and 'footprint' in result.stdout
    assert 'Наклон камеры' in result.stdout
    if flags:
        assert 'Без светофора' in result.stdout and 'без шлагбаума' in result.stdout
        assert 'Ожидание красного' not in result.stdout
    assert ('с парковкой и задним ходом' in result.stdout) == parking
    assert model.arm_requests == [True, False] and model.guided_count == 1
    assert model.mode == 4 and not model.armed and model.commands[-1] == 0.
    assert (attempts/'boot-85.once').is_file()
    if root.is_dir():
        run, = set(root.iterdir()) - existing
        info = json.loads((run/'run.json').read_text())
        assert info['no_light'] == info['no_gate'] == flags
        assert 'footprint' in (run/'result.txt').read_text()
        counts = json.loads((run/'summary.json').read_text())
        for topic in ('/cmd_vel', '/ap/cmd_vel', '/ap/status', '/ap/twist/filtered',
                      '/camera/image_raw/compressed', '/camera/camera_info', '/scan', '/odom',
                      '/perception/detections', '/mission/traffic_light/status', '/lane/error_m'):
            assert counts[topic] > 0, topic
        assert list((run/'bag').glob('*.mcap'))
    repeat = subprocess.run(base+['race', domain], capture_output=True, text=True, timeout=6)
    assert repeat.returncode == 1 and 'Повторный Arm' in repeat.stderr
    print('Prepared without Arm, stopped at obstacle, same boot rejected')


def check_floor(bench, model):
    case = model.scenario.removeprefix('floor_')
    if case in ('track_race', 'track_race_parking', 'track_race_flags', 'track_diagnose'):
        check_race_cli(bench, model)
        return
    no_gate = case.endswith('_no_gate')
    case = case.removesuffix('_no_gate')
    parking = case in ('track_park', 'track_park_obstacle', 'track_park_skip')
    if case in ('track_holds', 'track_reboot', 'track_prepared', 'track_slow_sync') or parking:
        from robocar_hardware.track import Track

        class ScriptedTrack(Track):
            """Exercise the actual supervisor and runtime with short scripted legs."""
            def __init__(self):
                super().__init__()
                self.index = 0
                self.started = None
                self.scan_config.update(parking=parking, parking_speed=.08, no_gate=no_gate)

            def decision(self, bench):
                phases = ['wait_green', 'brake_hold', 'gate_wait', 'done']
                if no_gate:
                    phases.remove('gate_wait')
                if parking:
                    phases.insert(2, 'park_select')
                    if case != 'track_park_skip':
                        phases.insert(3, 'park_hold')
                now = bench.now()*1e-9
                if self.allowed == phases[self.index] or self.started is not None:
                    if self.started is None:
                        self.started = now
                    elapsed = now-self.started
                    if parking and phases[self.index] == 'brake_hold' and elapsed < .9:
                        return now, 'park_survey', False, 0., .2
                    if parking and phases[self.index] == 'park_select':
                        self.parking_skipped = case == 'track_park_skip'
                        if elapsed < .6:
                            return now, 'park_align', False, 0., -.2
                        if elapsed < 1.4:
                            return now, 'park_return' if self.parking_skipped else 'park_enter', False, .08, 0.
                    if parking and phases[self.index] == 'park_hold':
                        if elapsed < 1.:
                            return now, 'park_reverse', False, -.08, 0.
                        if elapsed < 2.:
                            return now, 'park_exit', False, 0., -.2
                        if elapsed < 2.8:
                            return now, 'park_return', False, .08, 0.
                    if elapsed < .9:
                        return now, 'track', False, .08, .1
                    self.index += 1
                    self.started = None
                self.observe(now, phases[self.index], True, 0., 0.)
                return self.latest

        fsync = os.fsync
        def slow_sync(fd):
            # Boot 124: a blocked bench would lose /ap/time after 0.6 s.
            previous = bench.received['/ap/status']
            time.sleep(2.3)
            assert bench.received['/ap/status'] > previous
            assert not model.guided_count and not model.arm_requests and not model.commands
            fsync(fd)

        with TemporaryDirectory() as directory:
            try:
                with patch.object(os, 'fsync', slow_sync if case == 'track_slow_sync' else fsync):
                    bench.wrc_test('test-track', 85, Path(directory), track=ScriptedTrack(),
                                   prepared=case != 'track_holds')
            except RuntimeError as exc:
                if case == 'track_park_obstacle' and str(exc) == 'track_footprint':
                    assert model.mode == 4 and not model.armed and model.commands[-1] == 0.
                    assert min(model.commands) < 0 and model.arm_requests == [True, False]
                    print('Rear obstacle during reverse: Hold/Disarmed')
                    return
                if case != 'track_reboot' or 'STAT_BOOTCNT' not in str(exc):
                    raise
                assert not model.commands and not model.arm_requests and not model.guided_count
                assert not list(Path(directory).iterdir())
                print('Reboot before green: no attempt, no Guided or Arm')
                return
            assert case not in ('track_reboot', 'track_park_obstacle')
        assert model.arm_requests == [True, False]
        assert model.mode == 4 and not model.armed
        if parking:
            skip = case == 'track_park_skip'
            assert model.guided_count == model.hold_transitions == (4 if skip else 5)-int(no_gate)
            assert (min(model.commands) < 0) != skip
            assert any(not v and w for _, v, w in model.motion)
            print(f'Parking: skip={skip}, Guided={model.guided_count}, one Arm, Hold/Disarmed')
            return
        assert model.guided_count == model.hold_transitions == 3-int(no_gate)
        assert sum(v == 0 for v in model.commands) == model.guided_count
        print(f'Guided={model.guided_count}, one Arm, final Hold/Disarmed')
        return
    if case.startswith('track'):
        from robocar_hardware.track import perception
        faults = {
            'track_safety': ('emergency_stop', 'guided_lost'),
            'track_disarm': ('emergency_stop', 'guided_lost'),
            'track_status': ('guided_lost', 'unexpected_drive_feedback'),
            'track_camera': ('no_progress', 'sensor_timeout'),
            'track_scan': ('no_progress', 'sensor_timeout'),
            'track_odom': ('stale_odom', 'stop_unconfirmed', 'guided_lost', 'no_progress', 'sensor_timeout'),
            'track_obstacle': ('footprint', 'track_footprint'),
            'track_c1': ('footprint', 'track_footprint'),
            'track_overspeed': ('abnormal_velocity', 'odom_jump'),
            'track_stalled': ('no_progress',),
        }
        recovering = case in ('track_recover', 'track_recover_camera', 'track_recover_scan',
                              'track_recover_odom', 'track_lane', 'track_covered')
        with TemporaryDirectory() as directory:
            params = Path(directory)/'camera.yaml'
            params.write_text('lane_follower:\n  ros__parameters:\n    camera_pitch: 0.20\n')
            with perception(bench, params) as track:
                assert track.scan_config['speed'] == .15 and track.scan_config['start_behind_m'] == .20
                if case == 'track_offcourse':
                    track.scan_config['traffic_timeout'] = 3.
                    try:
                        bench.wrc_test('test-start', 85, Path(directory), track=track)
                    except RuntimeError as exc:
                        assert str(exc) == 'traffic_timeout' and track.wait_reason == 'lost_lane'
                    else:
                        raise AssertionError('No lane: expected a timeout before Arm')
                    assert not model.commands and not model.arm_requests and not model.guided_count
                    assert not (Path(directory)/'boot-85.once').exists()
                    assert not bench.count_publishers('/cmd_vel')
                    print('Off track: no commands, no attempt, no Guided or Arm')
                    return
                check_track(bench, model, case, track, directory, faults, recovering)
        return
    check_legs(bench, model, case)


def check_track(bench, model, case, track, directory, faults, recovering):
    try:
        bench.wrc_test('test-start', 85, Path(directory), track=track)
    except RuntimeError as exc:
        if not any(s in str(exc) for s in faults.get(case, ())):
            raise
        print('Confirmed stop:', exc)
    else:
        assert case in ('track', 'track_glitches', 'track_c1_noise') or recovering
        assert 2.87 < model.distance < 3.03
        assert max(model.commands) >= .29
    assert model.guided_count == (2 if recovering else 1)
    assert model.arm_requests == ([True] if case == 'track_disarm' else [True, False])
    assert model.mode == 4 and not model.armed
    if case == 'track_disarm':
        assert model.speed == 0. and len(model.commands) == 6
        print('External Disarm: no restart, Hold verified')
        return
    assert model.commands[-1] == 0
    assert model.commands.count(0.) == (2 if recovering else 1)
    if case == 'track_stalled':
        assert model.distance == 0. and len(model.commands) <= 265
    elif case == 'track_status':
        assert len(model.commands) <= 22
    elif case in faults:
        assert len(model.commands) <= 11
    print(case, model.distance, model.hold_transitions, len(model.commands))


def check_legs(bench, model, case):
    expected = {'blocked': 'obstacle', 'corner': 'obstacle_near_body',
                'false_rest': 'not_stationary', 'bad_profile': 'WRC2_RATE_I',
                'used_boot': 'Повторный Arm', 'wrong_boot': 'STAT_BOOTCNT'}
    expected.update(resume_drift='stationary_odom_drift', resume_obstacle='obstacle',
                    resume_denied='отклонил режим', resume_disarm='hold_lost')
    action = {'meter': 'test-meter', 'delayed': 'test-meter', 'check': 'check-floor',
              'turn_obstacle': 'test-left'}.get(case, 'test-short')
    # floor_corner already injects an obstacle near a rear corner.
    if case == 'route':
        action = 'test-corner'
    elif case.startswith('resume_') or case in ('resume', 'left', 'right'):
        action = 'test-'+case.split('_')[0]
    success = case in ('short', 'meter', 'check', 'delayed', 'route', 'resume', 'left', 'right')
    with TemporaryDirectory() as directory:
        attempts = Path(directory)
        marker = attempts / 'boot-85.once'
        if case == 'used_boot':
            marker.touch()
        try:
            bench.wrc_test(action, 84 if case == 'wrong_boot' else 85, attempts)
        except RuntimeError as exc:
            if success or expected.get(case, case) not in str(exc):
                raise
        else:
            assert success, 'expected rejection'
        assert not model.armed and model.mode == 4
        if case in ('check', 'blocked', 'false_rest', 'bad_profile', 'used_boot', 'wrong_boot', 'prearm'):
            assert not model.commands and not model.arm_requests
            assert marker.exists() == (case in ('used_boot', 'prearm'))
            assert model.holds == int(case == 'prearm')
        elif action in TRIALS:
            assert marker.exists()
            assert model.arm_requests == ([True] if case == 'resume_disarm' else [True, False])
            stops = [i for i, (_, v, w) in enumerate(model.motion) if not v and not w]
            trials = legs(bench.cfg, action)
            assert model.hold_transitions == len(stops) == (len(trials) if success else 1)
            assert stops[-1] == len(model.motion)-1
            assert model.guided_count == (len(trials) if success else 1+int(case == 'resume_denied'))
            start = 0
            for stop, run in zip(stops, trials):
                if start:
                    assert model.motion[start][0]-model.motion[start-1][0] >= 3.
                active = model.motion[start:stop]
                assert active and all((v == 0 and run.direction*w > 0) if run.direction
                                      else (v > 0 and w == 0) for _, v, w in active)
                start = stop+1
            if success:
                assert abs(model.yaw - sum(r.direction for r in trials)*math.pi/2) < .105
                assert abs(model.distance - sum(r.target for r in trials if not r.direction)) < .03
        else:
            assert marker.exists() and model.arm_requests == [True, False]
            print(f'Hold requests={model.holds}, transitions={model.hold_transitions}')
            # The finalizer also requests Hold if Disarm status has not arrived yet.
            assert model.holds in (1, 2) and model.hold_transitions == 1
            assert model.commands[-1] == 0 and min(model.commands[:-1]) > 0
            if success:
                assert abs(model.distance - TARGETS[action]) <= .03
            elif case == 'drive_timeout':
                assert model.distance == 0. and 37 <= len(model.commands) <= 41
            else:
                assert len(model.commands) <= 11
        print(f'{model.scenario}: commands={len(model.commands)}, Hold, Disarmed')


def main(scenario):
    if (not Path('/.dockerenv').exists() or os.listdir('/sys/class/net') != ['lo']
            or any(Path('/dev', d).exists() for d in ('ttyS3', 'ttyS0', 'video0'))):
        raise SystemExit('Only inside the isolated simulation container')
    rclpy.init(args=['--ros-args', '-p', 'ap_estimator_verified:=true'])
    bench = Bench(camera=True)
    runtime = Runtime()
    model = Model(bench.cfg, scenario)
    executor = SingleThreadedExecutor()
    executor.add_node(model)
    executor.add_node(runtime)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        if not bench.wait(6, lambda: all(k in bench.last for k in
                                         ('/odom', '/scan', '/camera/image_raw'))):
            raise RuntimeError(f'No sensor data: {list(bench.last)}')
        if scenario == 'resume':
            check_resume(bench, model)
            return
        if model.floor:
            check_floor(bench, model)
            return
        if model.wheels:
            _, _, fault = scenario.partition('_')
            try:
                with TemporaryDirectory() as directory:
                    attempts = Path(directory)
                    if fault == 'used_boot':
                        (attempts / 'boot-85.once').touch()
                    steady = fault == 'steady'
                    watchdog = fault == 'watchdog'
                    if steady or watchdog:
                        fault = ''
                    bench.wheel_test(84 if fault == 'wrong_boot' else 85, attempts,
                                     steady=steady, watchdog=watchdog)
                    assert (attempts / 'boot-85.once').exists()
            except RuntimeError as exc:
                expected = {'bad_profile': 'WRC2_RATE_I', 'arm_denied': 'Arm отклонён',
                            'usb_disarm': 'требуются Arm',
                            'used_boot': 'Повторный Arm', 'wrong_boot': 'STAT_BOOTCNT'}
                if not fault or expected.get(fault, fault) not in str(exc):
                    raise
            else:
                assert not fault, 'expected a rejection'
            assert model.mode == 4 and not model.armed
            if fault in ('bad_profile', 'prearm', 'used_boot', 'wrong_boot'):
                assert not model.commands and not model.arm_requests
            elif fault == 'arm_denied':
                assert not model.commands and model.arm_requests == [True, False]
            elif fault == 'usb_disarm':
                assert model.arm_requests == [True]
                assert model.holds == 1 and model.speed == 0.
                assert len(model.commands) >= 6 and all(v == 0 for v in model.commands[6:])
            else:
                assert model.arm_requests == [True, False]
                assert 1 <= len(model.commands) <= (32 if steady else 12) and model.commands[-1] == 0.
                assert all(v > 0. for v in model.commands[:-1])
                if not fault:
                    assert len(model.commands) >= (27 if steady else 9)
            print(f'{scenario}: commands={len(model.commands)}, Hold, Disarmed')
            return
        action, _, fault = scenario.partition('_')
        if action in ('meter', 'short', 'forward'):
            expected = ('obstacle' if action != 'forward' else None) if fault == 'side' else fault or None
            if scenario == 'forward_clearance':
                expected = None
        else:
            action, expected = 'meter', scenario
        try:
            bench.forward('test-' + action)
        except RuntimeError as exc:
            if str(exc) != expected:
                raise
        else:
            assert expected is None, 'fault did not stop the robot'
        bench.wait(0.5)
        print(f'{scenario}: commands={len(model.commands)}, holds={model.holds}, '
              f'final speed={model.speed:.5f} m/s')
        assert model.holds == 1 and model.mode == 4 and abs(model.speed) < 0.005
        assert model.commands[-1] == 0 and min(model.commands[:-1]) > 0
        if action == 'forward' and not expected:
            assert 9 <= len(model.commands) <= 12
        elif expected:
            assert len(model.commands) <= 11
        else:
            assert abs(model.distance - TARGETS['test-' + scenario]) <= 0.03
    finally:
        for name, stamps in [('camera', bench.camera_times), ('lidar', bench.scan_times)]:
            if len(stamps) > 1:
                dt = (stamps[-1]-stamps[0])*1e-9
                gap = max(b-a for a, b in zip(stamps, stamps[1:]))*1e-9
                print(f'{name}: {(len(stamps)-1)/dt:.2f} Hz, max gap {gap:.3f} s')
        executor.shutdown()
        thread.join()
        for node in (bench, runtime, model):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main(sys.argv[1])
