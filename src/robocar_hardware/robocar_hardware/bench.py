"""Operator commands. Only an explicit single-boot WRC trial may arm."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import fcntl
import math
import os
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.srv import GetParameters
from robocar_runtime.core import APClock
from sensor_msgs.msg import Image, LaserScan
from std_srvs.srv import SetBool, Trigger
import yaml

from .guard import (age, camera_error, footprint_blocked, footprint_hit, profile_errors, rover_error,
                    sensor_error, turn_clearance, valid_limits)
from .meter import RestCheck, StraightRun, TARGETS, TRIALS, legs, stationary
from .odometry import ekf_failure, sample


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def check_boot(directory, expected_boot, actual_boot):
    if (type(expected_boot) is not int or expected_boot <= 0
            or type(actual_boot) not in (int, float) or actual_boot != expected_boot):
        raise RuntimeError(f'Проверьте STAT_BOOTCNT: DDS={actual_boot}, ожидалось {expected_boot}')
    if (directory / f'boot-{expected_boot}.once').exists():
        raise RuntimeError(f'Повторный Arm запрещён: загрузка {expected_boot}')


def reserve_wheel_test(directory, expected_boot, actual_boot):
    """Consume one attempt per Pixhawk boot, even if Arm times out."""
    check_boot(directory, expected_boot, actual_boot)
    try:
        (directory / f'boot-{expected_boot}.once').touch(mode=0o600, exist_ok=False)
    except FileExistsError as exc:
        raise RuntimeError(f'Повторный Arm запрещён: загрузка {expected_boot}') from exc
    # Persist the directory entry before sending anything to the drive.
    fd = os.open(directory, os.O_DIRECTORY | os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


@contextmanager
def exclusive():
    with open('/tmp/bench-forward.lock', 'a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('Другой тест уже запущен') from exc
        yield


class Bench(Node):
    def __init__(self, camera=False):
        super().__init__('bench_operator')
        path = Path(get_package_share_directory('robocar_hardware')) / 'config/bench.yaml'
        self.cfg = yaml.safe_load(path.read_text())
        self.domain = self.context.get_domain_id()
        self.clock_ap = APClock()
        self.last = {}
        self.ap_poses = deque(maxlen=3)
        self.received = {}
        self.scan_times = []
        self.camera_times = []
        self.coast = None
        self.forwarded = False
        self.on_stand = False
        self.wheels_free = False
        self.clock_jump = False
        self.rest = None
        self.rest_error = None
        self.wait_perception = False
        self.turning = 0
        self.track = None
        self.watch_track_arm = False
        self.pause_mode = None
        if camera:
            self.create_subscription(Image, '/camera/image_raw',
                                     lambda m: self.observe('/camera/image_raw', m),
                                     qos_profile_sensor_data)
        for topic, cls in [('/ap/time', Time), ('/ap/status', Status),
                           ('/ap/pose/filtered', PoseStamped), ('/ap/twist/filtered', TwistStamped),
                           ('/scan', LaserScan), ('/odom', Odometry), ('/ap/cmd_vel', TwistStamped)]:
            self.create_subscription(cls, topic, lambda m, t=topic: self.observe(t, m),
                                     qos_profile_sensor_data)
        self.ready = self.create_client(Trigger, '/robocar/check_ready')
        self.control = self.create_client(SetBool, '/robocar/enable_control')
        self.params = self.create_client(GetParameters, '/ap/get_parameters')

    def now(self):
        return self.get_clock().now().nanoseconds

    def observe(self, topic, msg):
        if (self.track is not None and topic == '/camera/image_raw'
                and len(msg.data) != msg.step * msg.height):
            # Keep the original timestamp of the last complete frame.
            return
        self.last[topic] = msg
        self.received[topic] = time.monotonic()
        if topic == '/ap/time':
            self.clock_jump |= self.clock_ap.observe(ns(msg), self.now(), self.received[topic])
        elif topic == '/ap/pose/filtered':
            position = msg.pose.position
            self.ap_poses.append((ns(msg.header.stamp), position.x, position.y))
        elif topic == '/ap/status' and self.watch_track_arm:
            # A brief Safety or Disarm event can arrive during an RPC, before
            # the next motion tick. Never let a later good status erase it.
            if not msg.armed or not msg.flying or msg.failsafe or msg.vehicle_type != 1:
                self.track.emergency = True
        elif topic == '/scan':
            self.scan_times.append(ns(msg.header.stamp))
        elif topic == '/camera/image_raw':
            self.camera_times.append(ns(msg.header.stamp))
        elif topic == '/odom' and self.coast is not None:
            self.coast.append(msg)
        elif topic == '/ap/cmd_vel':
            reverse = (self.track is not None and self.track.scan_config.get('parking')
                       and msg.twist.linear.x < 0)
            if msg.twist.linear.x > 0 or msg.twist.angular.z != 0 or reverse:
                self.forwarded = True
        if self.rest is not None and not self.rest_error:
            # Latch transient faults even during mode, PreArm and Arm RPCs.
            try:
                if topic == '/odom':
                    self.rest.update(self.row(msg))
                elif topic == '/ap/status' and self.pause_mode is not None:
                    if (not msg.armed or not msg.flying or msg.failsafe or msg.vehicle_type != 1
                            or msg.mode not in self.pause_mode):
                        raise RuntimeError('hold_lost')
                elif topic == '/ap/twist/filtered':
                    v = msg.twist
                    if not (math.hypot(v.linear.x, v.linear.y) < .02 and abs(v.angular.z) < .04):
                        raise RuntimeError(
                            f'ap_not_stationary: vx={v.linear.x:.4f}, vy={v.linear.y:.4f} м/с, '
                            f'wz={v.angular.z:.4f} рад/с')
                elif topic in ('/scan', '/camera/image_raw', '/ap/cmd_vel'):
                    self.floor_at_rest()
            except (RuntimeError, ValueError) as exc:
                self.rest_error = str(exc)

    def wait(self, seconds, condition=lambda: False):
        end = time.monotonic() + seconds
        while not condition():
            remaining = end - time.monotonic()
            if remaining <= 0:
                return False
            rclpy.spin_once(self, timeout_sec=min(remaining, 0.05))
        return True

    def reserve_attempt(self, directory, expected, actual, check_hold):
        # fsync can take seconds while MCAP is being written. Only the disk
        # operation runs in the worker; ROS callbacks stay on the bench thread.
        start = time.monotonic()
        with ThreadPoolExecutor(max_workers=1) as writer:
            saved = writer.submit(reserve_wheel_test, directory, expected, actual)
            while not saved.done():
                check_hold()
                rclpy.spin_once(self, timeout_sec=.02)
            saved.result()
        elapsed = time.monotonic() - start
        print(f'Попытка №{expected} сохранена за {elapsed:.3f} с.', flush=True)
        if elapsed > 5.:
            raise RuntimeError('Запись попытки заняла больше 5 с, старт отменён')
        check_hold()

    def request(self, client, req):
        if not self.wait(1.0, client.service_is_ready):
            raise RuntimeError(f'{client.srv_name} недоступен')
        future = client.call_async(req)
        if not self.wait(1.5, future.done):
            raise RuntimeError(f'{client.srv_name}: нет ответа')
        response = future.result()
        if hasattr(response, 'success') and not response.success:
            raise RuntimeError(response.message)
        return response

    def read_profile(self, extra=False, require_wrc=False, floor=False, *, lap=False):
        profile = self.cfg['profile'].copy()
        if self.track is not None or lap:
            profile.update(self.cfg['track_profile'])
        keys = ['DDS_DOMAIN_ID', *profile]
        if extra:
            keys.extend(['DDS_ENABLE', 'SERIAL1_PROTOCOL', 'SERIAL1_BAUD', 'BRD_SER1_RTSCTS',
                         'AHRS_EKF_TYPE', 'EK3_ENABLE', 'EK3_SRC1_POSXY', 'EK3_SRC1_VELXY',
                         'EK3_SRC1_POSZ', 'EK3_SRC1_VELZ', 'EK3_SRC1_YAW', 'AHRS_OPTIONS',
                         'COMPASS_USE', 'ARMING_MAGTHRESH', 'WENC_POS_X', 'WENC_POS_Y',
                         'WENC_POS_Z', 'WENC2_POS_X', 'WENC2_POS_Y', 'WENC2_POS_Z'])
        values = {}
        # AP_DDS in Rover 4.7 accepts at most eight names per call.
        def read(names):
            for i in range(0, len(names), 8):
                batch = names[i:i+8]
                result = self.request(self.params, GetParameters.Request(names=batch))
                for name, value in zip(batch, result.values, strict=True):
                    values[name] = parameter_value_to_python(value)
                    if extra:
                        print(f'{name}: {values[name]}')

        read(keys)
        if extra and values.get('MOT_THR_MAX') == self.cfg['track_profile']['MOT_THR_MAX']:
            profile.update(self.cfg['track_profile'])
            print('Профиль трассы. Перед стендовыми тестами верните MOT_THR_MAX=40.')
        if require_wrc or floor or (extra and values.get('WRC_ENABLE') == 1):
            profile.update(self.cfg['wheel_checks'])
            profile.update(self.cfg['wheel_profile'])
            if floor:
                profile.update(self.cfg['floor_checks'])
            read([k for k in profile if k not in values] + ['STAT_BOOTCNT'])
        errors = profile_errors(values, profile, self.domain)
        if errors:
            raise RuntimeError('Профиль стенда: ' + '; '.join(errors))
        return values

    def fresh_status(self):
        msg = self.last.get('/ap/status')
        mono = time.monotonic()
        if msg is None or self.clock_jump or mono - self.received['/ap/status'] > 1.5:
            return None
        if self.clock_ap.problem(ns(msg.header.stamp), self.now(), mono, max_age=1.5):
            return None
        return msg

    def report_sector(self, scan):
        half = self.cfg['front_half_angle_rad']
        yaw = self.cfg['laser_yaw_rad']
        beams = ((r, math.remainder(scan.angle_min + yaw + i*scan.angle_increment, 2*math.pi))
                 for i, r in enumerate(scan.ranges)
                 if r == -math.inf or scan.range_min <= r <= scan.range_max)
        closest = min(((r, a) for r, a in beams if abs(a) <= half), default=None)
        info = 'нет измерений'
        if closest:
            r, a = closest
            info = ('ближе минимальной дальности' if r == -math.inf else
                    f'{r*100:.1f} см от лидара, {math.degrees(a):+.1f}° (влево плюс)')
        print(f'Сектор ±{math.degrees(half):.1f}°: {info} (порог 60 см только для стенда)')

    def estimator_failure(self):
        twist = self.last.get('/ap/twist/filtered')
        if twist is None or not self.ap_poses:
            return ''
        if abs(ns(twist.header.stamp)-self.ap_poses[-1][0]) > 150_000_000:
            return ''
        for topic in ('/ap/pose/filtered', '/ap/twist/filtered'):
            if time.monotonic()-self.received[topic] > .35:
                return ''
        v = twist.twist.linear
        return ekf_failure(self.ap_poses, math.hypot(v.x, v.y))

    def status(self, params):
        self.wait(3.0)
        print(f'ROS_DOMAIN_ID={self.domain} (граф контейнера)')
        for topic in ('/ap/time', '/ap/status', '/ap/pose/filtered', '/ap/twist/filtered',
                      '/scan', '/odom', '/camera/image_raw'):
            msg = self.last.get(topic)
            info = 'нет сообщений'
            if msg is not None:
                if topic == '/ap/time':
                    info = f'последний приём {time.monotonic()-self.received[topic]:.2f} с назад'
                elif topic.startswith('/ap/'):
                    info = self.clock_ap.problem(ns(msg.header.stamp), self.now(), time.monotonic(),
                                                 max_age=1.5 if topic == '/ap/status' else 0.5) or 'OK'
                else:
                    info = f'{msg.header.frame_id}, возраст {age(self.now(), msg):.3f} с'
            print(f'{topic}: {info}')
        if problem := self.estimator_failure():
            print(problem)
        if len(self.scan_times) >= 2 and self.scan_times[-1] > self.scan_times[0]:
            rate = (len(self.scan_times)-1)*1e9 / (self.scan_times[-1]-self.scan_times[0])
            print(f'C1: {rate:.2f} Гц')
            scan = self.last['/scan']
            if (scan.header.frame_id == 'laser_frame'
                    and 0 <= age(self.now(), scan) <= self.cfg['scan_timeout_s']):
                self.report_sector(scan)
                hit = footprint_hit(scan, self.cfg['laser_yaw_rad'])
                if hit == (0., 0.):
                    print('Габарит: объект ближе минимальной дальности лидара')
                elif hit is not None:
                    print(f'Габарит: от лидара X={hit[0]*100:+.1f} см, Y={hit[1]*100:+.1f} см '
                          '(X вперёд, Y влево)')
        times = self.camera_times
        if len(times) >= 2 and times[-1] > times[0]:
            image = self.last['/camera/image_raw']
            rate = (len(times)-1)*1e9 / (times[-1]-times[0])
            print(f'Камера: {image.width}×{image.height} {image.encoding}, {rate:.2f} Гц, '
                  f'{camera_error(self.now(), image, self.cfg) or "OK"}')
        status = self.fresh_status()
        if status is not None:
            print(f'Rover: mode={status.mode}, armed={status.armed}, flying={status.flying}, '
                  f'failsafe={list(status.failsafe)}')
        for topic in ('/cmd_vel', '/ap/cmd_vel'):
            name = self.resolve_topic_name(topic)
            print(f'{name}: издатели {self.count_publishers(name)}, '
                  f'подписчики {self.count_subscribers(name)}')
        if params:
            self.read_profile(extra=True)
        print('Проверка runtime:', self.request(self.ready, Trigger.Request()).message)

    def confirm_hold(self, disarmed=False):
        after = time.monotonic()

        def held():
            msg = self.fresh_status()
            return (msg is not None and self.received['/ap/status'] >= after
                    and msg.vehicle_type == 1 and msg.mode == 4 and (not disarmed or not msg.armed))

        if not self.wait(2.5, held):
            raise RuntimeError('Нет свежего подтверждения Hold=4' + (' и Disarm' if disarmed else '')
                               + '. Проверьте колёса, Safety и питание!')
        print(f'Подтверждён Hold=4, armed={self.last["/ap/status"].armed}.')

    def stop(self):
        self.request(self.control, SetBool.Request(data=False))
        # After an external Disarm the runtime relinquishes control without
        # requesting Hold. wheel_test's finally selects and verifies Hold.
        if self.wheels_free or self.watch_track_arm:
            status = self.fresh_status()
            if status is not None and not status.armed:
                return
        self.confirm_hold()

    def check_data(self):
        status = self.fresh_status()
        if status is None:
            raise RuntimeError('Нет свежих /ap/status и /ap/time')
        error = rover_error(status) or sensor_error(self.now(), self.last.get('/scan'),
                                                   self.last.get('/odom'), self.cfg,
                                                   on_stand=self.on_stand, wheels_free=self.wheels_free,
                                                   lap=self.track is not None)
        if error:
            raise RuntimeError(error)
        if self.wheels_free:
            velocity = self.last['/odom'].twist.twist
            if (math.hypot(velocity.linear.x, velocity.linear.y) > 0.18
                    or velocity.linear.x < -0.02 or abs(velocity.angular.z) > 0.30):
                raise RuntimeError('abnormal_velocity')

    def check_graph(self, publisher=None):
        cmd = self.resolve_topic_name('/cmd_vel')
        if self.count_publishers(cmd) != int(publisher is not None):
            raise RuntimeError('Обнаружен другой издатель /cmd_vel')
        subscribers = self.get_subscriptions_info_by_topic(cmd)
        if (sum(s.node_name == 'robocar_runtime' for s in subscribers) != 1
                or (publisher is not None and not publisher.get_subscription_count())):
            raise RuntimeError('Ожидается один подписчик runtime на /cmd_vel')
        out = self.resolve_topic_name('/ap/cmd_vel')
        outputs = self.get_publishers_info_by_topic(out)
        if len(outputs) != 1 or outputs[0].node_name != 'robocar_runtime':
            raise RuntimeError('Ожидается единственный выход robocar_runtime на /ap/cmd_vel')
        # The operator's own telemetry subscription does not count as a receiver.
        if not any(s.node_name == 'ap' and s.topic_type == 'geometry_msgs/msg/TwistStamped'
                   for s in self.get_subscriptions_info_by_topic(out)):
            raise RuntimeError('Нет получателя /ap/cmd_vel')

    def check_inputs(self, publisher=None):
        self.check_data()
        self.check_graph(publisher)

    def wheel_test(self, expected_boot, directory=Path('/wrc-attempts'), *, steady=False,
                   watchdog=False):
        """One forward pulse. Adapted from autorace-team b039cb1, bench/wheels.py."""
        self.wrc_test('test-wheels', expected_boot, directory, steady=steady, watchdog=watchdog)

    def floor_at_rest(self):
        pending = self.floor_sensors()
        if pending == 'stale_odom':
            return pending
        if not stationary(self.row(self.last['/odom'])):
            raise RuntimeError('not_stationary')
        return pending

    def floor_sensors(self):
        if self.rest_error:
            raise RuntimeError(self.rest_error)
        if '/ap/cmd_vel' in self.last:
            raise RuntimeError('До старта получены команды')
        error = sensor_error(self.now(), self.last.get('/scan'), self.last.get('/odom'), self.cfg,
                             lap=self.track is not None)
        waiting = self.wait_perception and self.track is not None
        if error and not (waiting and error == 'stale_scan'):
            if error == 'stale_odom' and waiting:
                problem = self.estimator_failure()
                if problem:
                    raise RuntimeError(problem)
                if self.pause_mode == (4,):
                    return error
                raise RuntimeError('stale_odom: нет свежей /odom. Проверьте robot status. '
                                   'При Discontinuous AP pose повторите подготовку после robot shutdown.')
            if error == 'obstacle':
                self.report_sector(self.last['/scan'])
            raise RuntimeError(error)
        camera = self.floor_checks(waiting=waiting)
        twist = self.last.get('/ap/twist/filtered')
        if (twist is None or self.clock_ap.problem(ns(twist.header.stamp), self.now(),
                                                    time.monotonic(), max_age=.35)):
            raise RuntimeError('stale_ap_twist')
        return error or camera

    def resume(self, publisher, select_mode, *, ready=None, timeout=None):
        """Only after a completed leg and a confirmed zero, never after a fault."""
        self.rest = RestCheck(self.cfg, resume_lap=self.track is not None)
        self.pause_mode = (4,)
        self.wait_perception = self.track is not None
        print(f'Проверка неподвижности в Hold/Armed: {self.rest.duration:.2f} с.', flush=True)
        deadline = time.monotonic() + (timeout or self.rest.duration + 1.)
        while True:
            pending = self.floor_at_rest()
            status = self.fresh_status()
            if (status is None or status.mode != 4 or status.vehicle_type != 1
                    or not status.armed or not status.flying or status.failsafe):
                raise RuntimeError('hold_lost')
            self.floor_graph()
            self.check_graph(publisher)
            if (not pending and self.rest.ready() and (ready is None or ready())
                    and (self.track is None or self.track.clear(self))):
                break
            if self.track is not None and self.track.emergency:
                raise RuntimeError('emergency_stop')
            if time.monotonic() >= deadline:
                raise RuntimeError('hold_timeout')
            rclpy.spin_once(self, timeout_sec=.05)
        self.wait_perception = False
        print(f'Покой в Hold подтверждён: {self.rest.count} отсчётов.', flush=True)
        self.pause_mode = (4, 15)
        select_mode(15)
        def guided():
            self.floor_at_rest()
            s = self.fresh_status()
            return s is not None and not rover_error(s)
        if not self.wait(1.5, guided):
            raise RuntimeError('Нет подтверждения Guided после Hold')
        self.pause_mode = (15,)
        self.request(self.ready, Trigger.Request())
        self.check_inputs(publisher)
        self.floor_graph()
        self.floor_at_rest()

    def wrc_test(self, action, expected_boot, directory=Path('/wrc-attempts'), *,
                 steady=False, watchdog=False, track=None, prepared=False):
        if prepared and action != 'test-track':
            raise ValueError('Подготовка действительна только для круга')
        if (track is not None) != (action in ('test-start', 'test-track')):
            raise ValueError('Для заезда нужен аппаратный контроллер трассы')
        floor = action in (*TARGETS, *TRIALS, 'check-floor') or track is not None
        self.track = track
        self.wait_perception = track is not None
        if track is not None:
            self.cfg['scan_timeout_s'] = .40
            self.cfg['meter']['camera_timeout_s'] = .40
        if (not floor and action != 'test-wheels') or (floor and (steady or watchdog)):
            raise ValueError('Недопустимый сценарий WRC')
        runs = legs(self.cfg, action) if action in (*TARGETS, *TRIALS) else []
        self.turning = runs[0].direction if runs else 0
        self.on_stand = self.wheels_free = not floor
        if (not valid_limits(self.cfg, on_stand=not floor) or (steady and watchdog)
                or (steady and not (1 < self.cfg['steady_duration_s'] <= 3
                                     and 1 <= self.cfg['steady_hold_s'] <= 1.5))
                or self.get_parameter('use_sim_time').value):
            raise RuntimeError('Недопустимые параметры стенда')
        self.wait(2.)

        def idle(expected_mode):
            s = self.fresh_status()
            return (s is not None and s.vehicle_type == 1 and not s.armed
                    and not s.failsafe and s.mode == expected_mode)

        def select_mode(number):
            result = self.request(mode, ModeSwitch.Request(mode=number))
            if not result.status or result.curr_mode != number:
                raise RuntimeError(f'Pixhawk отклонил режим {number}')

        def before_arm(expected_mode):
            if not idle(expected_mode):
                if self.fresh_status() is None:
                    raise RuntimeError('До Arm нет свежих /ap/status или /ap/time')
                raise RuntimeError(f'Ожидается Disarmed, режим {expected_mode}, без failsafe')
            self.check_graph()
            if floor:
                self.floor_graph()
                return self.floor_at_rest()
            for topic in ('/odom', '/scan', '/ap/status', '/ap/time'):
                if self.count_publishers(topic) != 1:
                    raise RuntimeError(f'Нужен один издатель {topic}')
            if '/ap/cmd_vel' in self.last:
                raise RuntimeError('До старта получены команды')
            odom = self.last.get('/odom')
            error = sensor_error(self.now(), self.last.get('/scan'), odom, self.cfg,
                                 on_stand=True, wheels_free=True)
            if error or not stationary(self.row(odom)):
                raise RuntimeError(error or 'not_stationary')

        before_arm(4)
        params = self.read_profile(require_wrc=True, floor=floor)
        check_boot(directory, expected_boot, params.get('STAT_BOOTCNT'))
        if floor:
            aligned = prepared and track.aligned
            self.rest = RestCheck(self.cfg, resume_lap=aligned)
            if prepared and not aligned:
                # After carrying the rover, check the fresh odom stream and AP
                # velocities together, before reserving this boot or arming.
                self.rest.duration = max(self.rest.duration, 5.)
                print('Проверка покоя после переноса: 5 с.', flush=True)
            if not self.wait(self.rest.duration + 1, lambda: self.rest_error or self.rest.ready()):
                raise RuntimeError('Недостаточная частота одометрии в покое')
            before_arm(4)
            if track is None and (len(set(self.camera_times)) < 3 or len(set(self.scan_times)) < 3):
                raise RuntimeError('Недостаточно кадров или сканов')
            print(f'Покой: {self.rest.count} отсчётов, WRC, загрузка {expected_boot}.')
            if track is None:
                self.report_sector(self.last['/scan'])
            if action == 'check-floor':
                self.rest = None
                print('Проверка без Arm завершена, Hold/Disarmed.')
                return
        arm = self.create_client(ArmMotors, '/ap/arm_motors')
        mode = self.create_client(ModeSwitch, '/ap/mode_switch')
        prearm = self.create_client(Trigger, '/ap/prearm_check')
        if track is not None:
            # Like autorace-team lap_node, follow the current pose while waiting
            # in Hold. Freeze the latest pose again for the Arm transition.
            self.rest.waiting_light = True
            track.wait_green(self, lambda: before_arm(4))
            self.rest.waiting_light = False
            self.wait_perception = False
            if prepared:
                # The light can stay red for minutes. Re-read the counter before
                # committing the attempt; never follow a reboot to a new number.
                boot = self.request(self.params, GetParameters.Request(names=['STAT_BOOTCNT']))
                if len(boot.values) != 1:
                    raise RuntimeError('Нет STAT_BOOTCNT')
                check_boot(directory, expected_boot, parameter_value_to_python(boot.values[0]))
                before_arm(4)
                track.confirm_green(self)
            if not track.clear(self):
                raise RuntimeError('start_blocked')
        self.reserve_attempt(directory, expected_boot, params.get('STAT_BOOTCNT'),
                             lambda: before_arm(4))
        if track is not None:
            track.confirm_green(self)
            if not track.clear(self):
                raise RuntimeError('start_blocked')
        attempted = confirmed = False
        try:
            select_mode(15)
            if not self.wait(2., lambda: idle(15)):
                raise RuntimeError('Нет подтверждения Guided')
            self.request(prearm, Trigger.Request())
            before_arm(15)
            if track is not None:
                track.confirm_green(self)
                if not track.clear(self):
                    raise RuntimeError('start_blocked')
            attempted = True
            if not self.request(arm, ArmMotors.Request(arm=True)).result:
                raise RuntimeError('Arm отклонён')
            if not self.wait(2., lambda: (s := self.fresh_status()) is not None
                             and not rover_error(s)):
                raise RuntimeError('Arm или Safety не подтверждены')
            confirmed = True
            self.watch_track_arm = track is not None
            self.check_inputs()
            self.request(self.ready, Trigger.Request())
            publisher = self.create_publisher(TwistStamped, '/cmd_vel', 1)
            if not self.wait(1., lambda: publisher.get_subscription_count() > 0):
                raise RuntimeError('Нет подписчика /cmd_vel')
            self.check_inputs(publisher)
            if floor:
                self.floor_graph()
                self.floor_at_rest()
                if track is not None:
                    track.drive(self, publisher, select_mode, action)
                for index, run in enumerate(runs):
                    self.turning = run.direction
                    if index:
                        feedback = self.last.get('/ap/cmd_vel')
                        if (not self.forwarded or feedback is None or feedback.twist.linear.x != 0
                                or feedback.twist.angular.z != 0):
                            raise RuntimeError('Нет подтверждённого нуля перед паузой')
                        # The previous leg's stop is not feedback for the next one.
                        self.last.pop('/ap/cmd_vel')
                        self.received.pop('/ap/cmd_vel')
                        self.forwarded = False
                        self.resume(publisher, select_mode)
                    print(f'Этап {index+1}/{len(runs)}: {run.label}', flush=True)
                    self.drive_distance(publisher, run)
            else:
                self.pulse(publisher, steady=steady, watchdog=watchdog)
            if not self.forwarded:
                raise RuntimeError('Нет подтверждения /ap/cmd_vel')
            if steady:
                # Observe the armed Hold on USB before the final Disarm.
                end = time.monotonic() + self.cfg['steady_hold_s']
                while (remaining := end - time.monotonic()) > 0:
                    s = self.fresh_status()
                    if (s is None or s.vehicle_type != 1 or not s.armed
                            or s.mode != 4 or s.failsafe):
                        raise RuntimeError('Потерян Hold или Arm')
                    self.check_graph(publisher)
                    rclpy.spin_once(self, timeout_sec=min(remaining, .05))
        finally:
            self.watch_track_arm = False
            self.rest = None
            self.pause_mode = None
            disarm_rejected = False
            try:
                # Rover returns false for a redundant Disarm. Never infer that
                # Arm failed from a cached pre-Arm status after an RPC timeout.
                status = self.fresh_status()
                if confirmed and status is not None and not status.armed:
                    print('Зафиксирован внешний Disarm, проверяю Hold.')
                elif attempted:
                    disarm_rejected = not self.request(arm, ArmMotors.Request(arm=False)).result
                    if disarm_rejected:
                        print('DDS Disarm вернул false. Проверьте остановку!', file=sys.stderr)
            finally:
                if not idle(4):
                    select_mode(4)
                self.confirm_hold(disarmed=True)
        if disarm_rejected:
            raise RuntimeError('DDS Disarm вернул false; Hold/Disarmed подтверждены позже')
        print('Проезд завершён. Сверьте путь и выбег рулеткой.' if floor else
              'Импульс завершён. Сверьте оба энкодера по USB.')

    def floor_checks(self, *, waiting=False):
        error = camera_error(self.now(), self.last.get('/camera/image_raw'), self.cfg)
        if error and not (waiting and error == 'stale_camera'):
            raise RuntimeError(error)
        if self.track is None and footprint_blocked(self.last['/scan'], self.cfg['laser_yaw_rad']):
            raise RuntimeError('obstacle_near_body')
        if self.turning:
            error = turn_clearance(self.last['/scan'], self.cfg)
            if error:
                raise RuntimeError(error)
        return error

    def floor_graph(self):
        for topic in ('/odom', '/scan', '/camera/image_raw', '/ap/status', '/ap/time',
                      '/ap/pose/filtered', '/ap/twist/filtered'):
            if self.count_publishers(topic) != 1:
                raise RuntimeError(f'Нужен один издатель {topic}')

    def check_feedback(self, start, now, direction=0):
        output = '/ap/cmd_vel'
        if now - self.received.get(output, start) > self.cfg['meter']['feedback_timeout_s']:
            raise RuntimeError('missing_drive_feedback')
        if output in self.last:
            twist = self.last[output].twist
            if direction:
                if twist.linear.x != 0. or not 0 < direction*twist.angular.z <= .30:
                    raise RuntimeError('unexpected_drive_feedback')
            elif not 0 < twist.linear.x <= 0.10 or twist.angular.z != 0.:
                raise RuntimeError('unexpected_drive_feedback')

    def forward(self, action='test-forward'):
        self.on_stand = action == 'test-forward'
        run = None if action == 'test-forward' else StraightRun(self.cfg, action)
        if (not valid_limits(self.cfg, on_stand=self.on_stand)
                or self.get_parameter('use_sim_time').value):
            raise RuntimeError('Недопустимые параметры стенда')
        self.wait(2.0)
        self.check_inputs()
        if run:
            self.floor_checks()
            self.floor_graph()
            if len(set(self.camera_times)) < 3 or len(set(self.scan_times)) < 3:
                raise RuntimeError('Недостаточно кадров или сканов')
        self.read_profile()
        self.request(self.ready, Trigger.Request())
        publisher = self.create_publisher(TwistStamped, '/cmd_vel', 1)
        if not self.wait(1, lambda: publisher.get_subscription_count() > 0):
            raise RuntimeError('Нет подписчика /cmd_vel')
        self.check_inputs(publisher)
        if '/ap/cmd_vel' in self.last:
            raise RuntimeError('Перед испытанием поступали команды привода')
        if run:
            self.floor_checks()
            self.floor_graph()
            if not stationary(self.row(self.last['/odom'])):
                raise RuntimeError('not_stationary')
            self.drive_distance(publisher, run)
        else:
            self.pulse(publisher)
        if not self.forwarded:
            raise RuntimeError('Передача положительной команды в /ap/cmd_vel не подтверждена')
        print('Проверьте фактический останов обоих колёс и выполните Disarm.')

    def row(self, odom):
        stamp = ns(odom.header.stamp)
        return sample(stamp, stamp, odom.pose.pose, odom.twist.twist,
                      age(self.now(), odom), enu=False)

    @contextmanager
    def enabled(self, publisher):
        try:
            self.request(self.control, SetBool.Request(data=True))
            yield
        finally:
            try:
                self.send(publisher, 0.0)
            finally:
                self.stop()

    def drive_distance(self, publisher, run):
        previous = None
        try:
            with self.enabled(publisher):
                if self.rest is not None:
                    self.floor_at_rest()
                    self.rest = None
                    self.pause_mode = None
                start = next_send = time.monotonic()
                while True:
                    self.check_data()
                    self.floor_checks()
                    odom = self.last['/odom']
                    if odom is not previous:
                        run.update(self.row(odom))
                        previous = odom
                    now = time.monotonic()
                    self.check_feedback(start, now, run.direction)
                    if now - start >= run.timeout:
                        raise RuntimeError('drive_timeout')
                    if run.finished:
                        self.coast = []
                        break
                    if now >= next_send:
                        self.check_graph(publisher)
                        self.floor_graph()
                        now = time.monotonic()
                        if now - start >= run.timeout:
                            raise RuntimeError('drive_timeout')
                        if now - next_send > 0.15:
                            raise RuntimeError('command_gap')
                        if run.direction:
                            self.send(publisher, 0., run.command())
                        else:
                            self.send(publisher, run.command())
                        next_send = now + 0.10
                    rclpy.spin_once(self, timeout_sec=min(0.02, max(0, next_send-now)))
            # Keep odometry received while disable/Hold was in progress.
            self.wait(0.6)
            status = self.fresh_status()
            if status is None or status.mode != 4 or status.failsafe:
                raise RuntimeError('hold_lost')
            rows = [self.row(m) for m in self.coast]
            for row in rows:
                run.update(row)
            if (len(rows) < 3 or not 0 <= age(self.now(), self.coast[-1]) <= self.cfg['odom_timeout_s']
                    or not all(stationary(row) for row in rows[-3:])):
                raise RuntimeError('stop_unconfirmed')
            run.check_target()
        finally:
            self.coast = None
            print(f'Цель {run.label}, /odom: {run.result()}', flush=True)

    def pulse(self, publisher, *, steady=False, watchdog=False):
        duration = self.cfg['steady_duration_s' if steady else 'duration_s']
        with self.enabled(publisher):
            start = time.monotonic()
            deadline = start + duration
            # At 10 Hz, leave room for expiry and coast inside the USB time limit.
            for _ in range(30 if steady else 7 if watchdog else 10):
                self.check_inputs(publisher)
                if time.monotonic() >= deadline:
                    break
                self.send(publisher, self.cfg['speed_m_s'])
                # Check every incoming observation, including short-lived obstacles.
                next_send = min(time.monotonic() + 0.10, deadline)
                while (remaining := next_send - time.monotonic()) > 0:
                    rclpy.spin_once(self, timeout_sec=min(remaining, 0.02))
                    self.check_data()
                    if self.wheels_free:
                        self.check_feedback(start, time.monotonic())
            if watchdog:
                # Require the runtime to stop independently, before the
                # context manager sends the final zero and disables control.
                end = time.monotonic() + .65
                while (remaining := end - time.monotonic()) > 0:
                    rclpy.spin_once(self, timeout_sec=min(remaining, .02))
                    self.check_graph(publisher)
                    s = self.fresh_status()
                    if s is not None and s.mode == 4 and s.armed and not s.failsafe:
                        feedback = self.last.get('/ap/cmd_vel')
                        if (feedback is not None and self.forwarded
                                and feedback.twist.linear.x == feedback.twist.angular.z == 0.):
                            print('После пропажи команд подтверждены ноль и Hold/Armed.')
                            break
                    else:
                        self.check_data()
                else:
                    raise RuntimeError('watchdog_timeout')

    def send(self, publisher, speed, yaw_rate=0.):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(speed)
        msg.twist.angular.z = float(yaw_rate)
        publisher.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    track_actions = ('test-start', 'test-track')
    parser.add_argument('action', choices=['status', 'stop', 'shutdown', 'check-floor', 'test-forward',
                                           'test-wheels', *TARGETS, *TRIALS, *track_actions])
    parser.add_argument('--params', action='store_true')
    parser.add_argument('--domain', type=int)
    parser.add_argument('--boot', type=int)
    scenario = parser.add_mutually_exclusive_group()
    scenario.add_argument('--steady', action='store_true')
    scenario.add_argument('--watchdog', action='store_true')
    args = parser.parse_args()
    if (args.steady or args.watchdog) and args.action != 'test-wheels':
        parser.error('--steady и --watchdog только для test-wheels')
    if args.action in ('test-wheels', 'check-floor', *TRIALS, *track_actions) and args.boot is None:
        parser.error('Требуется --boot <STAT_BOOTCNT по USB>')
    if args.boot is not None and args.action not in ('test-wheels', 'check-floor', *TARGETS, *TRIALS, *track_actions):
        parser.error('--boot только для WRC')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Bench(camera=args.action in ('status', 'check-floor', *TARGETS, *TRIALS, *track_actions))
    try:
        if args.action == 'status':
            node.status(args.params)
        elif args.action == 'shutdown':
            node.confirm_hold(disarmed=True)
        elif args.action == 'stop':
            node.stop()
        else:
            if args.domain != node.domain:
                raise RuntimeError('Проверьте ROS_DOMAIN_ID терминала и контейнера')
            token = f'{args.action.removeprefix("test-").upper()} {node.domain}'
            prompt = 'Только на подставке! Колёса вывешены, питание под рукой. Импульс до 1 с.'
            if args.action in (*TARGETS, *TRIALS):
                route = ' → Hold → '.join(run.label for run in legs(node.cfg, args.action))
                prompt = (f'ПРОЕЗД {route} по полу! Проверены привод и остановки, '
                          'свободно 3×2 м, оператор у выключателя.')
            if args.action == 'test-wheels':
                if args.watchdog:
                    token = f'WATCHDOG {node.domain}'
                    prompt = ('Только на подставке! Вывешенные колёса, оператор у выключателя.'
                              ' Вперёд до 0,10 м/с, 7 команд, затем пропажа команд до 0,65 с.')
                if args.steady:
                    token = f'STEADY {node.domain}'
                    prompt = ('Только на подставке! Вывешенные колёса, оператор у выключателя.'
                              ' Вперёд до 0,10 м/с до 3 с, Hold до 1,5 с. Нужен USB --steady.')
                prompt += ' WRC: Guided, Arm и Disarm автоматически. Объекты лидара игнорируются.'
            if args.action in (*TARGETS, *TRIALS) and args.boot is not None:
                prompt += f' WRC: Guided, Arm и Disarm автоматически. Загрузка {args.boot}.'
                token += f' {args.boot}'
            if args.action in track_actions:
                route = 'до зоны торможения' if args.action == 'test-start' else 'полный круг без парковки'
                prompt = (f'ПРОЕЗД ПО ПОЛУ: {route}. До 0,30 м/с. Arm по зелёному, Hold, Disarm автоматически. '
                          'После краткого сбоя датчика движение может возобновиться автоматически. '
                          'Согласованы трасса и загрузка, USB снят, оператор у выключателя.')
                token += f' {args.boot}'
            if args.action != 'check-floor' and (
                    not sys.stdin.isatty() or input(f'{prompt} Введите {token}: ') != token):
                raise RuntimeError('Отменено')
            with exclusive():
                if args.action == 'test-wheels':
                    node.wheel_test(args.boot, steady=args.steady, watchdog=args.watchdog)
                elif args.action in track_actions:
                    from .track import perception
                    with perception(node) as track:
                        node.wrc_test(args.action, args.boot, track=track)
                elif args.boot is not None:
                    node.wrc_test(args.action, args.boot)
                else:
                    node.forward(args.action)
    except (RuntimeError, ValueError, OSError, EOFError, KeyboardInterrupt) as exc:
        print(f'{args.action}: {exc or "прервано"}', file=sys.stderr)
        if args.action == 'stop' or args.action.startswith('test-'):
            print('При движении снимите тяговое питание! Проверьте Hold и Disarm.', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
