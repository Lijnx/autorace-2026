"""ROS 2 adapter for steering and the sensor watchdog."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Float32, String
import yaml

from .control import Steering, front_range, stop_reason
from .vision import LaneDetector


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
        self.blocked = False
        self.yaw_rate = None

        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, sensor)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, sensor)
        self.create_subscription(LaserScan, '/scan', self.on_scan, sensor)
        self.debug_pub = self.create_publisher(Image, '/lane/debug', sensor)
        self.error_pub = self.create_publisher(Float32, '/lane/error_m', 1)
        status = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/lane/status', status)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 1) if drive else None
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
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish(0., 0.)
        node.destroy_node()
        rclpy.try_shutdown()
