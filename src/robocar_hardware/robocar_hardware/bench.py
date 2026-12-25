"""Short-lived operator commands. Never arm, select Guided or write AP parameters."""
import argparse
from contextlib import contextmanager
import fcntl
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
from ardupilot_msgs.msg import Status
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
                    sensor_error, valid_limits)
from .meter import StraightRun, TARGETS, stationary
from .odometry import sample


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


class Bench(Node):
    def __init__(self, camera=False):
        super().__init__('bench_operator')
        path = Path(get_package_share_directory('robocar_hardware')) / 'config/bench.yaml'
        self.cfg = yaml.safe_load(path.read_text())
        self.domain = self.context.get_domain_id()
        self.clock_ap = APClock()
        self.last = {}
        self.received = {}
        self.scan_times = []
        self.camera_times = []
        self.coast = None
        self.forwarded = False
        self.on_stand = False
        self.clock_jump = False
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
        self.last[topic] = msg
        self.received[topic] = time.monotonic()
        if topic == '/ap/time':
            self.clock_jump |= self.clock_ap.observe(ns(msg), self.now(), self.received[topic])
        elif topic == '/scan':
            self.scan_times.append(ns(msg.header.stamp))
        elif topic == '/camera/image_raw':
            self.camera_times.append(ns(msg.header.stamp))
        elif topic == '/odom' and self.coast is not None:
            self.coast.append(msg)
        elif topic == '/ap/cmd_vel' and msg.twist.linear.x > 0:
            self.forwarded = True

    def wait(self, seconds, condition=lambda: False):
        end = time.monotonic() + seconds
        while not condition():
            remaining = end - time.monotonic()
            if remaining <= 0:
                return False
            rclpy.spin_once(self, timeout_sec=min(remaining, 0.05))
        return True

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

    def read_profile(self, extra=False):
        keys = ['DDS_DOMAIN_ID', *self.cfg['profile']]
        if extra:
            keys.extend(['DDS_ENABLE', 'SERIAL1_PROTOCOL', 'SERIAL1_BAUD', 'BRD_SER1_RTSCTS',
                         'AHRS_EKF_TYPE', 'EK3_ENABLE', 'EK3_SRC1_POSXY', 'EK3_SRC1_VELXY',
                         'EK3_SRC1_POSZ', 'EK3_SRC1_VELZ', 'EK3_SRC1_YAW', 'AHRS_OPTIONS',
                         'COMPASS_USE', 'ARMING_MAGTHRESH', 'WENC_POS_X', 'WENC_POS_Y',
                         'WENC_POS_Z', 'WENC2_POS_X', 'WENC2_POS_Y', 'WENC2_POS_Z'])
        values = {}
        # AP_DDS in Rover 4.7 accepts at most eight names per call.
        for i in range(0, len(keys), 8):
            batch = keys[i:i+8]
            result = self.request(self.params, GetParameters.Request(names=batch))
            for name, value in zip(batch, result.values, strict=True):
                values[name] = parameter_value_to_python(value)
                if extra:
                    print(f'{name}: {values[name]}')
        errors = profile_errors(values, self.cfg['profile'], self.domain)
        if errors:
            raise RuntimeError('Профиль стенда: ' + '; '.join(errors))

    def fresh_status(self):
        msg = self.last.get('/ap/status')
        mono = time.monotonic()
        if msg is None or self.clock_jump or mono - self.received['/ap/status'] > 1.5:
            return None
        if self.clock_ap.problem(ns(msg.header.stamp), self.now(), mono, max_age=1.5):
            return None
        return msg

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
        if len(self.scan_times) >= 2 and self.scan_times[-1] > self.scan_times[0]:
            rate = (len(self.scan_times)-1)*1e9 / (self.scan_times[-1]-self.scan_times[0])
            print(f'C1: {rate:.2f} Гц')
            scan = self.last['/scan']
            if (scan.header.frame_id == 'laser_frame'
                    and 0 <= age(self.now(), scan) <= self.cfg['scan_timeout_s']):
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
        self.confirm_hold()

    def check_data(self):
        status = self.fresh_status()
        if status is None:
            raise RuntimeError('Нет свежих /ap/status и /ap/time')
        error = rover_error(status) or sensor_error(self.now(), self.last.get('/scan'),
                                                   self.last.get('/odom'), self.cfg,
                                                   on_stand=self.on_stand)
        if error:
            raise RuntimeError(error)

    def check_inputs(self, publisher=None):
        self.check_data()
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
        if not any(s.node_name != self.get_name() and s.topic_type == 'geometry_msgs/msg/TwistStamped'
                   for s in self.get_subscriptions_info_by_topic(out)):
            raise RuntimeError('Нет получателя /ap/cmd_vel')

    def floor_checks(self):
        error = camera_error(self.now(), self.last.get('/camera/image_raw'), self.cfg)
        if error:
            raise RuntimeError(error)
        if footprint_blocked(self.last['/scan'], self.cfg['laser_yaw_rad']):
            raise RuntimeError('obstacle_near_body')

    def floor_graph(self):
        for topic in ('/odom', '/scan', '/camera/image_raw', '/ap/status', '/ap/time'):
            if self.count_publishers(topic) != 1:
                raise RuntimeError(f'Нужен один издатель {topic}')
        if not any(s.node_name == 'ap' for s in self.get_subscriptions_info_by_topic('/ap/cmd_vel')):
            raise RuntimeError('Не найден получатель ap')

    def check_feedback(self, start, now):
        output = '/ap/cmd_vel'
        if now - self.received.get(output, start) > self.cfg['meter']['feedback_timeout_s']:
            raise RuntimeError('missing_drive_feedback')
        if output in self.last:
            twist = self.last[output].twist
            if not 0 < twist.linear.x <= 0.10 or twist.angular.z != 0.:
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
                start = next_send = time.monotonic()
                while True:
                    self.check_data()
                    self.floor_checks()
                    odom = self.last['/odom']
                    if odom is not previous:
                        run.update(self.row(odom))
                        previous = odom
                    now = time.monotonic()
                    self.check_feedback(start, now)
                    if now - start >= run.timeout:
                        raise RuntimeError('drive_timeout')
                    if run.finished:
                        self.coast = []
                        break
                    if now >= next_send:
                        self.check_inputs(publisher)
                        self.floor_graph()
                        if time.monotonic() - next_send > 0.15:
                            raise RuntimeError('command_gap')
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
            if abs(run.forward - run.target) > run.p['distance_tolerance_m']:
                raise RuntimeError('distance_error')
        finally:
            self.coast = None
            print(f'Цель {run.target:.2f} м, /odom: {run.result()}')

    def pulse(self, publisher):
        with self.enabled(publisher):
            deadline = time.monotonic() + self.cfg['duration_s']
            for _ in range(10):
                self.check_inputs(publisher)
                if time.monotonic() >= deadline:
                    break
                self.send(publisher, self.cfg['speed_m_s'])
                # Check every incoming observation, including short-lived obstacles.
                next_send = min(time.monotonic() + 0.10, deadline)
                while (remaining := next_send - time.monotonic()) > 0:
                    rclpy.spin_once(self, timeout_sec=min(remaining, 0.02))
                    self.check_data()

    def send(self, publisher, speed):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(speed)
        publisher.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['status', 'stop', 'shutdown', 'test-forward', *TARGETS])
    parser.add_argument('--params', action='store_true')
    parser.add_argument('--domain', type=int)
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Bench(camera=args.action == 'status' or args.action in TARGETS)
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
            prompt = ('Только на подставке! Колёса вывешены, питание под рукой. Импульс до 1 с.'
                      if args.action == 'test-forward' else
                      f'ПРОЕЗД {TARGETS[args.action]:.2f} м по полу! Проверены привод и остановки, '
                      'свободно 3×2 м, оператор у выключателя.')
            if not sys.stdin.isatty() or input(f'{prompt} Введите {token}: ') != token:
                raise RuntimeError('Отменено')
            with open('/tmp/bench-forward.lock', 'a') as lock:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as exc:
                    raise RuntimeError('Другой тест уже запущен') from exc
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
