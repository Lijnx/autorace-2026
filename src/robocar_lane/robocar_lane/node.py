"""ROS 2 adapter for steering and the sensor watchdog."""
from collections import deque
import math
from pathlib import Path
import signal
from threading import Event

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TwistStamped
from lane_vision.camera_guard import picture_fault
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import Float32, String
import yaml

from .control import Steering, front_range, stop_reason
from .vision import LaneDetector


class LaneFollower(Node):
    def __init__(self, *, supervisor=None, **kwargs):
        super().__init__('lane_follower', **kwargs)
        self.supervisor = supervisor
        config = Path(get_package_share_directory('robocar_lane')) / 'config' / 'lane.yaml'
        defaults = yaml.safe_load(config.read_text())['lane_follower']['ros__parameters']
        race = self.declare_parameter('race', False, ParameterDescriptor(read_only=True)).value
        if race:
            defaults.update(yaml.safe_load(config.with_name('race.yaml').read_text())
                            ['lane_follower']['ros__parameters'])
            if not self.get_parameter('use_sim_time').value:
                defaults.update(yaml.safe_load(config.with_name('race_robot.yaml').read_text())
                                ['lane_follower']['ros__parameters'])
        self.p = {
            key: self.declare_parameter(key, value, ParameterDescriptor(read_only=True)).value
            for key, value in defaults.items()
        }
        drive = self.declare_parameter('drive', False, ParameterDescriptor(read_only=True)).value
        if drive and not self.get_parameter('use_sim_time').value:
            raise ValueError('Drive is simulation-only. Physical preview requires drive:=false')
        if supervisor and (drive or not race or self.get_parameter('use_sim_time').value):
            raise ValueError('A hardware supervisor requires passive real-time race perception')
        if race:
            from mission_handlers.mission.mission_manager import MissionManager
            from vision_msgs.msg import Detection2DArray
            self.p['clock_skew'] = .025 if self.get_parameter('use_sim_time').value else 0.
            self.p['require_red'] = supervisor is not None
            self.p['parking_imu'] = self.p['parking'] and self.get_parameter('use_sim_time').value
            if not (0 < self.p['speed'] <= .15 and 0 < self.p['max_yaw_rate'] <= .30
                    and 0 < self.p['straight_speed'] <= .30
                    and 0 < self.p['roadworks_speed'] <= .10
                    and 0 < self.p['gate_approach_speed'] <= .12
                    and 0 < self.p['acceleration'] <= .32 and 0 < self.p['braking'] <= .24
                    and 0 < self.p['stop_tolerance_m'] < self.p['stop_inside_m'] <= .24
                    and self.p['green_min_s'] >= .11 and self.p['red_min_s'] >= .8
                    and 0 < self.p['max_blind_deg'] <= 55 < self.p['travel_half_angle_deg'] <= 180
                    and .25 <= self.p['min_usable_share'] <= 1.
                    and self.p['green_frames'] >= 3 and self.p['gate_frames'] >= 3
                    and self.p['gate_flag_scans'] >= 3
                    and 0 < self.p['detector_timeout'] <= .40 and 0 < self.p['scan_timeout'] <= .40
                    and 0 <= self.p['start_behind_m'] <= .23 and 0 < self.p['no_progress_s'] <= 25.
                    and 0 < self.p['odom_timeout'] <= .35
                    and .135 <= self.p['gate_stop_m'] <= .46 and self.p['gate_open_s'] >= .40
                    and 3. <= self.p['gate_clear_s'] < self.p['gate_timeout']
                    and .655 <= self.p['gate_clear_m'] <= 1.
                    and .16 <= self.p['gate_half_width_m'] <= .25
                    and 0 < self.p['gate_line_contrast'] <= 255
                    and 0 < self.p['gate_line_spread_m'] <= .03
                    and .18 < self.p['gate_line_lock_m'] < .70
                    and 0 <= self.p['gate_line_adjust_m'] <= .10
                    and 0 < self.p['gate_seen_s'] <= .60
                    and 0 < self.p['gate_after_m'] < self.p['gate_limit_m'] <= 7.30
                    and 0 < self.p['finish_limit_m'] <= 2.25
                    and 0 < self.p['max_duration_s'] <= 600 and 0 < self.p['max_travel_m'] <= 30
                    and 2.55 <= self.p['brake_m'] <= 2.8
                    and self.p['brake_hold_s'] >= 1. and self.p['gate_wait_s'] >= .5):
                raise ValueError('Unsafe race parameters')
            if self.p.get('measure_roadworks') and not (
                    .25 < self.p['block_gap_min_m'] < self.p['block_gap_max_m'] <= .80
                    and .20 <= self.p['block_entry_m'] <= .60
                    and .08 <= self.p['block_depth_m'] <= .20
                    and 0 < self.p['gap_share'] <= 1.):
                raise ValueError('Invalid roadworks geometry')
        self.race = MissionManager(self.p, supervised_start=supervisor is not None) if race else None
        if not (0 < self.p['speed'] <= .40 and 0 < self.p['max_yaw_rate'] <= 1.25
                and 0 < self.p['camera_timeout'] <= .4 and 0 < self.p['scan_timeout'] <= .5
                and .35 <= self.p['stop_range'] < self.p['clear_range']
                and 0 < self.p['front_half_angle'] <= math.pi and self.p['integral_limit'] >= 0
                and all(math.isfinite(v) for v in self.p.values() if isinstance(v, float))):
            raise ValueError('Invalid velocity or watchdog limits')
        self.steering = Steering(self.p)
        self.bridge = CvBridge()
        self.calibration = self.detector = None
        self.image_stamp = self.scan_stamp = None
        self.error = self.distance = self.state = None
        self.target_stamp = None
        self.target_phase = None
        self.target_visible = False
        self.following_history = False
        self.blocked = False
        self.yaw_rate = None

        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, sensor)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, sensor)
        self.create_subscription(LaserScan, '/scan', self.on_scan, sensor)
        if race:
            self.headings = deque(maxlen=32)
            if self.p['parking_imu']:
                self.create_subscription(Imu, '/imu', self.on_imu, sensor)
            self.create_subscription(Odometry, '/odom', self.on_odom, sensor)
            self.create_subscription(Detection2DArray, '/perception/detections',
                                     self.on_detections, 1)
            self.create_subscription(String, '/motion_control/status', self.on_motion, 1)
            self.mission_pub = self.create_publisher(String, '/mission/manager/status', 1)
            self.light_pub = self.create_publisher(String, '/mission/traffic_light/status', 1)
            self.gate_pub = self.create_publisher(String, '/mission/barrier/status', 1)
        self.debug_pub = self.create_publisher(Image, '/lane/debug', sensor)
        self.error_pub = self.create_publisher(Float32, '/lane/error_m', 1)
        status = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/lane/status', status)
        topic = '/state_machine/cmd_vel_raw' if race else '/cmd_vel'
        self.cmd_pub = self.create_publisher(TwistStamped, topic, 1) if drive else None
        self.create_timer(.025, self.control)
        self.get_logger().info('Drive enabled' if drive else 'Preview only: no /cmd_vel publisher')

    def on_motion(self, msg):
        if self.race.phase != 'done' and msg.data not in ('RAW_CMD', 'WAITING', 'HOLD'):
            self.race.fault = self.race.fault or msg.data

    def on_detections(self, msg):
        from mission_handlers.common.detection_utils import get_detection_confidence
        stamp = Time.from_msg(msg.header.stamp).nanoseconds*1e-9
        now = self.get_clock().now().nanoseconds*1e-9
        if not -self.p['clock_skew'] <= now-stamp <= self.p['detector_timeout']:
            return
        labels = {d.id for d in msg.detections if get_detection_confidence(d) >= .5}
        self.race.detections(stamp, labels)
        if self.supervisor:
            self.supervisor.red_confirmed = self.race.red_confirmed
        light = self.race.light.upper()
        if self.race.phase == 'wait_green' and light == 'GREEN':
            light = ('GREEN_CONFIRMED' if self.race.green_confirmed()
                     else 'GREEN_CANDIDATE')
        self.light_pub.publish(String(data=light))
        self.gate_pub.publish(String(data=self.race.barrier.upper()))

    def on_info(self, msg):
        calibration = (msg.width, msg.height, tuple(msg.k), tuple(msg.d), msg.distortion_model)
        if calibration == self.calibration:
            return
        self.calibration = calibration
        self.detector = self.error = None
        if (msg.distortion_model not in ('', 'plumb_bob', 'rational_polynomial')
                or len(msg.d) not in (0, 4, 5, 8, 12, 14)
                or not all(math.isfinite(v) for v in (*msg.k, *msg.d))
                or msg.k[0] <= 0 or msg.k[4] <= 0):
            self.get_logger().error('Require calibrated pinhole camera intrinsics')
            return
        self.detector = LaneDetector(msg.k, msg.d, self.p)

    def on_image(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.image_stamp is not None and stamp <= self.image_stamp:
            return
        if not self.race:
            self.image_stamp = stamp
            self.error = self.yaw_rate = None
        if (self.detector is None or self.calibration[:2] != (msg.width, msg.height)
                or now - stamp > self.p['camera_timeout']
                or (self.race and stamp-now > self.p['clock_skew'])):
            return
        try:
            if self.race:
                self.race.camera_fault = picture_fault(msg)
                if self.race.camera_fault:
                    self.target_visible = False
                    return
            bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            at_finish = self.race is not None and self.race.phase in ('finish', 'cross_line')
            at_start = self.race is not None and self.race.phase in ('wait_green', 'accelerate')
            lane = self.detector.detect(bgr, finish=at_finish, start=at_start)
            if self.race:
                self.race.image(stamp, lane, self.detector, bgr)
                self.image_stamp = stamp
                self.target_visible = lane.error is not None
                if self.target_visible:
                    self.target_stamp = stamp
                    self.target_phase = self.race.phase
                    self.yaw_rate = None
        except (CvBridgeError, cv2.error, ValueError) as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=2.0)
            return
        if not self.race or self.target_visible:
            self.error = lane.error
        if lane.error is not None:
            self.error_pub.publish(Float32(data=lane.error))
        if self.debug_pub.get_subscription_count():
            debug = self.bridge.cv2_to_imgmsg(self.detector.debug(bgr, lane), 'bgr8')
            debug.header = msg.header
            self.debug_pub.publish(debug)

    def on_scan(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.scan_stamp is not None and stamp <= self.scan_stamp:
            return
        self.scan_stamp = stamp
        self.distance = front_range(msg, self.p['laser_yaw'], self.p['front_half_angle'])
        if self.race:
            self.race.scan(self.scan_stamp, msg)

    def on_imu(self, msg):
        q = msg.orientation
        if (msg.orientation_covariance[0] == -1 or msg.header.frame_id != 'imu_link'
                or not .98 < q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w < 1.02):
            self.headings.clear()
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds*1e-9
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.headings.append((stamp, yaw))

    def on_odom(self, msg):
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if not .98 < q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w < 1.02:
            yaw = math.nan
        stamp = Time.from_msg(msg.header.stamp).nanoseconds*1e-9
        heading = None
        if self.headings:
            closest, angle = min(self.headings, key=lambda row: abs(row[0]-stamp))
            if abs(closest-stamp) <= .075:
                heading = angle
        jumps = self.race.jumps
        self.race.odom(stamp, (pos.x, pos.y, yaw), msg.twist.twist.linear.x,
                       msg.twist.twist.angular.z, heading)
        if self.race.jumps != jumps:
            self.get_logger().warning('Скачок /odom: сохраняю позу, жду свежие данные.')

    def publish(self, speed, yaw_rate):
        if self.cmd_pub is None:
            return
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        cmd.twist.linear.x = speed
        cmd.twist.angular.z = yaw_rate
        self.cmd_pub.publish(cmd)

    def control(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.race:
            if self.supervisor:
                self.race.release = self.supervisor.allowed == self.race.phase
                self.race.resume_sensors = self.supervisor.allowed == 'sensor_pause'
                if self.supervisor.pause_request.is_set():
                    self.supervisor.pause_request.clear()
                    self.race.stop(self.supervisor.pause_reason)
                if self.count_publishers('/perception/detections') > 1:
                    self.race.fault = 'detector_conflict'
            # A missed observation cannot extend the lifetime of a steering
            # target. Only bridge gaps during continuous travel on this leg.
            if (self.target_stamp is None or now-self.target_stamp > self.p['camera_timeout']
                    or (not self.target_visible and (
                        self.target_phase != self.race.phase or self.race.pause_reason
                        or self.race.phase in ('wait_green', 'brake_hold', 'gate_wait', 'park_return')))):
                self.error = self.yaw_rate = None
            if self.error is not None and self.yaw_rate is None:
                self.yaw_rate = self.steering.update(self.error, self.target_stamp)
            v, w, state = self.race.command(now, self.error, self.yaw_rate, self.distance)
            by_history = self.race.history.active and v > 0
            if self.following_history != by_history:
                self.following_history = by_history
                self.get_logger().info('Еду по ранее измеренному центру полосы.' if by_history
                                       else 'Завершено движение по истории полосы.')
            if self.supervisor:
                self.supervisor.wait_reason = self.race.wait_reason
                if self.race.parking and self.race.phase == 'park_align':
                    self.supervisor.parking_skipped = self.race.parking.source == 'skip'
                self.supervisor.observe(now, state, self.race.can_release, v, w)
            if (self.cmd_pub and self.race.start is not None and self.race.phase != 'done'
                    and self.count_publishers('/cmd_vel') != 1):
                v, w, state = self.race.stop('publisher_conflict')
            self.publish(v, w)
            if state != self.state:
                stamps = (self.race.image_stamp, self.race.scan_stamp, self.race.odom_stamp)
                ages = [round(now-t, 3) if t is not None else None for t in stamps]
                if not self.supervisor or self.race.start is not None:
                    self.get_logger().info(f'{state} s={self.race.travel:.3f} t={now:.3f} ages={ages}')
                if state == 'roadworks' and self.race.layout is not None:
                    a, b, c = self.race.layout.near
                    side = 'left' if self.race.side == 1 else 'right'
                    self.get_logger().info(f'Blocks: first={side} gaps={b-a:.3f},{c-b:.3f} m')
                if state == 'gate_wait':
                    self.get_logger().info(
                        f'Stop line s={self.race.line_target:.3f} m, '
                        f'recent gate={self.race.gate_visible(now)}')
                if state in ('gate_cross', 'gate_timeout'):
                    self.get_logger().info(
                        f'Gate closed at stop={self.race.closed_at_stop}, '
                        f'open frames={self.race.seen_open}, clear since={self.race.clear_since}, '
                        f'flag scans={self.race.gate_flag.count}, release={self.race.gate_release}')
                if state == 'park_align':
                    parking = self.race.parking
                    cell = ('left', 'right')[parking.cell] if parking.cell is not None else 'unknown'
                    self.get_logger().info(f'Parking: free={cell} by={parking.source} '
                                           f'near={parking.near:.3f} m')
                if state == 'sensor_pause':
                    self.get_logger().warning(f'Ожидание данных: {self.race.pause_reason}')
                self.state = state
                self.status_pub.publish(String(data=state))
                self.mission_pub.publish(String(data=state.upper()))
            return
        reason = stop_reason(now, self.image_stamp, self.scan_stamp,
                             self.error, self.distance, self.p, self.blocked)
        if reason == 'obstacle':
            self.blocked = True
        if reason:
            self.steering.reset()
            self.yaw_rate = None
            self.publish(0., 0.)
        else:
            self.blocked = False
            if self.yaw_rate is None:
                self.yaw_rate = self.steering.update(self.error, self.image_stamp)
            self.publish(self.p['speed'], self.yaw_rate)
        state = reason or ('tracking' if self.cmd_pub else 'preview')
        if state != self.state:
            self.get_logger().info(state)
            self.state = state
            self.status_pub.publish(String(data=state))


def main(args=None):
    # Keep the ROS context alive until the last zero has been sent on Ctrl-C.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LaneFollower()
    stopping = Event()
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not stopping.is_set():
            executor.spin_once(timeout_sec=.05)
    finally:
        if rclpy.ok():
            node.publish(0., 0.)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
