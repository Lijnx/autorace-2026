"""Passive measurements in Hold. No command publishers or service clients."""
import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import fcntl
import json
import math
import sys
import time

from ardupilot_msgs.msg import Status
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robocar_runtime.core import APClock, wrap
from tf2_msgs.msg import TFMessage

from .odometry import ekf_failure, heading, sample, summarize


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def require_hold(msg):
    if msg.vehicle_type != 1 or msg.mode != 4 or msg.armed or msg.flying or msg.failsafe:
        raise RuntimeError('Требуются Rover, Hold, Disarm и отсутствие failsafe')


def runtime_present(inputs, outputs):
    if inputs or len(outputs) > 1:
        raise RuntimeError('Посторонний издатель команд')
    # Fast DDS can discover the endpoint before its ROS node name.
    if not outputs or outputs[0].node_name == '_NODE_NAME_UNKNOWN_':
        return False
    if (outputs[0].node_name != 'robocar_runtime'
            or outputs[0].topic_type != 'geometry_msgs/msg/TwistStamped'):
        raise RuntimeError('Посторонний издатель /ap/cmd_vel')
    return True


def check_transform(odom, transform):
    pose = odom.pose.pose
    t = transform.transform
    if not (math.hypot(pose.position.x - t.translation.x,
                       pose.position.y - t.translation.y) < 1e-6
            and abs(wrap(heading(pose.orientation) - heading(t.rotation))) < 1e-6):
        raise ValueError('Поза /odom расходится с TF odom → base_footprint')


class Observer(Node):
    def __init__(self, odom):
        super().__init__('bench_measure', start_parameter_services=False)
        self.odom = odom
        self.clock_ap = APClock()
        self.status_stamp = None
        self.pending = {}
        self.samples = []
        self.started = None
        self.last_pair = None
        topics = [('/ap/time', Time), ('/ap/status', Status),
                  ('/cmd_vel', TwistStamped), ('/ap/cmd_vel', TwistStamped)]
        if odom:
            topics.extend([('/odom', Odometry), ('/tf', TFMessage)])
        else:
            topics.extend([('/ap/pose/filtered', PoseStamped), ('/ap/twist/filtered', TwistStamped)])
        for topic, cls in topics:
            self.create_subscription(cls, topic, lambda m, t=topic: self.observe(t, m),
                                     qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds

    def observe(self, topic, msg):
        if topic in ('/cmd_vel', '/ap/cmd_vel'):
            raise RuntimeError(f'Во время замера поступила команда {topic}')
        if topic == '/ap/time':
            if self.clock_ap.observe(ns(msg), self.now(), time.monotonic()):
                raise RuntimeError('Скачок времени AP или Linux')
        elif topic == '/ap/status':
            require_hold(msg)
            self.status_stamp = ns(msg.header.stamp)
        elif self.started is None:
            return
        elif topic == '/tf':
            for tf in msg.transforms:
                if tf.header.frame_id == 'odom' and tf.child_frame_id == 'base_footprint':
                    self.pair(topic, tf)
        else:
            if topic == '/odom':
                if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint':
                    raise ValueError('Ожидается /odom: odom → base_footprint')
            elif msg.header.frame_id != 'base_link':
                raise ValueError(f'{topic}: ожидается base_link')
            self.pair(topic, msg)

    def pair(self, topic, msg):
        self.pending[topic] = msg
        if len(self.pending) < 2:
            return
        if self.odom:
            p, t = self.pending['/odom'], self.pending['/tf']
        else:
            p, t = self.pending['/ap/pose/filtered'], self.pending['/ap/twist/filtered']
        a, b = ns(p.header.stamp), ns(t.header.stamp)
        now, mono = self.now(), time.monotonic()
        if self.odom:
            if a != b:
                return
            check_transform(p, t)
            age = (now - a) * 1e-9
            if not 0 <= age <= 0.5:
                raise ValueError('Устаревшая или будущая метка /odom')
            row = sample(a, a, p.pose.pose, p.twist.twist, age, enu=False)
        else:
            if abs(a - b) > 50_000_000:
                return
            for stamp in (a, b):
                problem = self.clock_ap.problem(stamp, now, mono)
                if problem:
                    raise ValueError(problem)
            age = (now - min(a, b) - self.clock_ap.offset) * 1e-9
            row = sample(a, b, p.pose, t.twist, age, enu=True)
        self.pending.clear()
        self.last_pair = mono
        if not self.samples:
            print('Замер начался.', file=sys.stderr, flush=True)
        self.samples.append(row)

    def record(self, seconds, *, preparing=False):
        if self.get_parameter('use_sim_time').value:
            raise RuntimeError('Требуются реальные часы')
        deadline = time.monotonic() + 5.0
        while True:
            rclpy.spin_once(self, timeout_sec=0.05)
            mono = time.monotonic()
            runtime = runtime_present(self.count_publishers('/cmd_vel'),
                                      self.get_publishers_info_by_topic('/ap/cmd_vel'))
            problem = ('Нет /ap/status' if self.status_stamp is None else
                       self.clock_ap.problem(self.status_stamp, self.now(), mono, max_age=1.5))
            if problem or not runtime:
                if self.started is not None or mono >= deadline:
                    raise RuntimeError(problem or 'Нет robocar_runtime на /ap/cmd_vel')
                continue
            if self.started is None:
                self.started = datetime.now(timezone.utc).isoformat()
                self.last_pair = mono
                deadline = mono + seconds + 2.0
            if mono - self.last_pair > 0.5 or mono > deadline:
                topics = '/odom и /tf' if self.odom else '/ap/pose/filtered и /ap/twist/filtered'
                raise RuntimeError(f'Нет непрерывной серии согласованных пар {topics}')
            if preparing and not self.odom and len(self.samples) >= 3:
                latest = self.samples[-1]
                poses = [(s.stamp_ns, s.x_m, s.y_m) for s in self.samples[-3:]]
                error = ekf_failure(poses, math.hypot(latest.vx_m_s, latest.vy_m_s))
                if error:
                    raise RuntimeError(error)
            if self.samples and self.samples[-1].stamp_ns - self.samples[0].stamp_ns >= seconds * 10**9:
                return


def write_report(node, args):
    """Keep the original samples even when the completed series fails validation."""
    report = dict(start_utc=node.started, settings=vars(args), metrics=None,
                  samples=[asdict(row) for row in node.samples])
    print('Источник:', 'odom + TF' if args.odom else 'Pixhawk ENU', file=sys.stderr)
    try:
        report['metrics'] = summarize(node.samples, args.distance_m, args.turn_deg)
    except ValueError as exc:
        report['error'] = str(exc)
        print(f'Серия отклонена: {exc}', file=sys.stderr)
    else:
        for name, value in report['metrics'].items():
            print(f'  {name}: {value:.6g}', file=sys.stderr)
    json.dump(report, sys.stdout, allow_nan=False)
    return 3 if 'error' in report else 0


def main():
    parser = argparse.ArgumentParser(description='Пассивный замер при запрещённой тяге',
                                     allow_abbrev=False)
    parser.add_argument('domain', type=int)
    parser.add_argument('--seconds', type=int, default=60)
    parser.add_argument('--odom', action='store_true', help='Проверять /odom и TF вместо позы AP')
    target = parser.add_mutually_exclusive_group()
    target.add_argument('--distance-m', type=float, help='Эталон прямого участка, вперёд +')
    target.add_argument('--turn-deg', type=float, help='Эталон поворота, влево +')
    args = parser.parse_args()
    if not 3 <= args.seconds <= 180:
        parser.error('Продолжительность от 3 до 180 с')
    for value in (args.distance_m, args.turn_deg):
        if value is not None and (not math.isfinite(value) or value == 0):
            parser.error('Нужен конечный ненулевой эталон')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Observer(args.odom)
    try:
        if node.context.get_domain_id() != args.domain:
            raise RuntimeError('ROS_DOMAIN_ID на хосте и в контейнере различаются')
        with open('/tmp/bench-forward.lock', 'a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError('Стенд занят другим замером или тестом') from exc
            node.record(args.seconds)
        return write_report(node, args)
    except (RuntimeError, ValueError, OSError, KeyboardInterrupt) as exc:
        print(f'Замер прерван: {exc or "отмена оператором"}', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
