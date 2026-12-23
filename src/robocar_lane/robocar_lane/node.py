"""ROS 2 adapter: PR13 camera lane following + map-based obstacle avoidance."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path as NavPath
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

FALLBACK_OFFSET = 0.14


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LaneFollower(Node):
    def __init__(self):
        super().__init__('lane_follower')
        config = Path(get_package_share_directory('robocar_lane')) / 'config' / 'lane.yaml'
        defaults = yaml.safe_load(config.read_text())['lane_follower']['ros__parameters']
        self.p = {
            key: self.declare_parameter(key, value, ParameterDescriptor(read_only=True)).value
            for key, value in defaults.items()
        }
        drive = self.declare_parameter('drive', False, ParameterDescriptor(read_only=True)).value
        p = self.p
        if not (0 < p['speed'] <= .40 and 0 < p['max_yaw_rate'] <= 1.25
                and 0 < p['camera_timeout'] <= .4 and 0 < p['scan_timeout'] <= .5
                and .35 <= p['stop_range'] < p['clear_range']
                and 0 < p['front_half_angle'] <= math.pi and p['integral_limit'] >= 0
                and 0 < p['avoid_trigger'] < p['stop_range'] + .5
                and p['emergency_range'] < p['stop_range']
                and all(math.isfinite(v) for v in p.values() if isinstance(v, float))):
            raise ValueError('Invalid velocity or watchdog limits')
        self.steering = Steering(p)
        self.bridge = CvBridge()
        self.calibration = self.detector = None
        self.image_stamp = self.scan_stamp = None
        self.error = self.distance = self.state = None
        self.blocked = False
        self.yaw_rate = None

        self.mode = 'tracking'
        self.path = None
        self.path_stamp = None
        self.odom = None
        self.odom_stamp = None
        self.pitch_rate = 0.0
        self.obs_odom = None
        self.trig_hist = []
        self.clear_since = None
        self.wait_path_since = None

        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        sub = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, sensor)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, sensor)
        self.create_subscription(LaserScan, '/scan', self.on_scan, sensor)
        self.create_subscription(Odometry, '/odom', self.on_odom, sub)
        self.create_subscription(Imu, '/imu', self.on_imu, sensor)
        self.create_subscription(NavPath, '/perception/planned_path', self.on_path, sub)
        self.debug_pub = self.create_publisher(Image, '/lane/debug', sensor)
        self.error_pub = self.create_publisher(Float32, '/lane/error_m', 1)
        status = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/lane/status', status)
        self.cmd_pub = self.create_publisher(TwistStamped, '/state_machine/cmd_vel_raw', 1) if drive else None
        self.create_timer(.025, self.control)
        self.get_logger().info('Drive enabled' if drive else 'Preview only: no /cmd_vel publisher')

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
        if self.image_stamp is not None and stamp <= self.image_stamp <= now:
            return
        self.image_stamp = stamp
        self.error = self.yaw_rate = None
        if (self.detector is None or self.calibration[:2] != (msg.width, msg.height)
                or now - stamp > self.p['camera_timeout']):
            return
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            lane = self.detector.detect(bgr)
        except (CvBridgeError, cv2.error, ValueError) as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=2.0)
            return
        self.error = lane.error
        if self.error is not None:
            self.error_pub.publish(Float32(data=self.error))
        if self.debug_pub.get_subscription_count():
            debug = self.bridge.cv2_to_imgmsg(self.detector.debug(bgr, lane), 'bgr8')
            debug.header = msg.header
            self.debug_pub.publish(debug)

    def on_scan(self, msg):
        self.scan_stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.distance = front_range(msg, self.p['laser_yaw'], self.p['front_half_angle'])
        self._monitor_obstacle(msg)

    def on_odom(self, msg):
        self.odom = msg
        self.odom_stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9

    def on_imu(self, msg):
        self.pitch_rate = msg.angular_velocity.y

    def on_path(self, msg):
        self.path = msg
        self.path_stamp = self.get_clock().now().nanoseconds * 1e-9

    def _front_hits(self, scan):
        pts = []
        yaw = self.p['laser_yaw']
        half = self.p['front_half_angle']
        lx = self.p.get('laser_x', -0.130)
        for i, d in enumerate(scan.ranges):
            if not math.isfinite(d) or d < scan.range_min or d > scan.range_max:
                continue
            a = scan.angle_min + i * scan.angle_increment + yaw
            if abs(math.atan2(math.sin(a), math.cos(a))) <= half and d < self.p['avoid_trigger']:
                pts.append((lx + d * math.cos(a), d * math.sin(a)))
        return pts

    def _to_odom(self, x, y):
        o = self.odom
        px, py = o.pose.pose.position.x, o.pose.pose.position.y
        th = yaw_of(o.pose.pose.orientation)
        c, s = math.cos(th), math.sin(th)
        return px + c * x - s * y, py + s * x + c * y

    def _to_base(self, ox, oy):
        o = self.odom
        px, py = o.pose.pose.position.x, o.pose.pose.position.y
        th = yaw_of(o.pose.pose.orientation)
        c, s = math.cos(th), math.sin(th)
        dx, dy = ox - px, oy - py
        return c * dx + s * dy, -s * dx + c * dy

    def _monitor_obstacle(self, scan):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.odom is None:
            return
        pts = self._front_hits(scan)
        if pts:
            cx = sum(p[0] for p in pts) / len(pts)
            cy = sum(p[1] for p in pts) / len(pts)
            ox, oy = self._to_odom(cx, cy)
            d = min(math.hypot(p[0], p[1]) for p in pts)
            self.trig_hist.append((now, d, ox, oy))
            self.trig_hist = [h for h in self.trig_hist if now - h[0] <= self.p['trigger_persist']]
            if self.mode == 'avoiding':
                self.obs_odom = (ox, oy)
        else:
            self.trig_hist = []

    def _trigger_ready(self):
        h = self.trig_hist
        if len(h) < 3 or abs(self.pitch_rate) > self.p['pitch_rate_gate']:
            return False
        if h[-1][0] - h[0][0] < self.p['trigger_persist'] * 0.8:
            return False
        xs = [p[2] for p in h]; ys = [p[3] for p in h]
        return (max(xs) - min(xs) < 0.12) and (max(ys) - min(ys) < 0.12)

    def publish(self, speed, yaw_rate):
        if self.cmd_pub is None:
            return
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        cmd.twist.linear.x = speed
        cmd.twist.angular.z = yaw_rate
        self.cmd_pub.publish(cmd)

    def set_status(self, s):
        if s != self.state:
            self.get_logger().info(s)
            self.state = s
            self.status_pub.publish(String(data=s))

    def _pursuit(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if (self.path is None or self.path_stamp is None
                or now - self.path_stamp > self.p['path_timeout'] or not self.path.poses):
            return None
        target = None
        for pose in self.path.poses:
            x, y = pose.pose.position.x, pose.pose.position.y
            if x > 0 and math.hypot(x, y) >= self.p['avoid_lookahead']:
                target = (x, y); break
        if target is None:
            for pose in reversed(self.path.poses):
                x, y = pose.pose.position.x, pose.pose.position.y
                if x > 0.05:
                    target = (x, y); break
        if target is None:
            return None
        x, y = target
        k = 2.0 * y / (x * x + y * y)
        v = self.p['avoid_speed'] / (1.0 + 1.5 * abs(k))
        v = max(0.04, min(self.p['avoid_speed'], v))
        w = max(-self.p['avoid_max_yaw'], min(self.p['avoid_max_yaw'], v * k))
        return v, w

    def _fallback_cmd(self):
        """Geometric avoidance when the planner has no path: hold a lateral
        offset opposite to the obstacle, using the camera error."""
        if self.error is None or self.obs_odom is None or self.odom is None:
            return None
        _, by = self._to_base(*self.obs_odom)
        desired = -FALLBACK_OFFSET if by > 0.0 else FALLBACK_OFFSET
        err = self.error + desired
        yaw = self.steering.update(err, self.image_stamp)
        return self.p['avoid_speed'], yaw

    def control(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        p = self.p
        if self.distance is not None and self.distance < p['emergency_range']:
            self.steering.reset(); self.yaw_rate = None
            self.publish(0., 0.); self.set_status('emergency'); return
        if self.scan_stamp is None or not 0 <= now - self.scan_stamp <= p['scan_timeout']:
            self.steering.reset(); self.publish(0., 0.); self.set_status('stale_scan'); return

        if self.mode == 'tracking':
            if self._trigger_ready():
                self.mode = 'avoiding'
                self.obs_odom = (self.trig_hist[-1][2], self.trig_hist[-1][3])
                self.clear_since = self.wait_path_since = None
                self.steering.reset()
                self.set_status('avoiding')
            else:
                reason = stop_reason(now, self.image_stamp, self.scan_stamp,
                                     self.error, self.distance, p, self.blocked)
                if reason == 'obstacle':
                    self.blocked = True
                if reason:
                    self.steering.reset(); self.yaw_rate = None
                    self.publish(0., 0.)
                else:
                    self.blocked = False
                    if self.yaw_rate is None:
                        self.yaw_rate = self.steering.update(self.error, self.image_stamp)
                    self.publish(p['speed'], self.yaw_rate)
                self.set_status(reason or ('tracking' if self.cmd_pub else 'preview'))
                return

        if self.mode == 'avoiding':
            behind = False
            if self.obs_odom is not None and self.odom is not None:
                bx, _ = self._to_base(*self.obs_odom)
                behind = bx < p['obstacle_behind_x']
            clear = self.distance is None or self.distance > p['avoid_clear']
            if clear and behind:
                self.clear_since = self.clear_since or now
                if now - self.clear_since >= p['clear_hold']:
                    self.mode = 'tracking'
                    self.obs_odom = None; self.trig_hist = []
                    self.steering.reset(); self.yaw_rate = None
                    self.set_status('tracking'); return
            else:
                self.clear_since = None
            cmd = self._pursuit()
            st = 'avoiding'
            if cmd is None:
                cmd = self._fallback_cmd()
                st = 'avoid_fallback'
            if cmd is None:
                self.publish(0., 0.)
                self.set_status('wait_path')
                self.wait_path_since = self.wait_path_since or now
                if clear and now - self.wait_path_since > 2.0:
                    self.mode = 'tracking'; self.obs_odom = None
                return
            self.wait_path_since = None
            self.publish(*cmd)
            self.set_status(st)

    def destroy_node(self):
        self.publish(0., 0.)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish(0., 0.)
        node.destroy_node()
        rclpy.try_shutdown()
