
"""Finish line recognition handler."""

import math
import threading
import time

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from cv_bridge import CvBridge, CvBridgeError
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

from .finish_detector import FinishProjector, detect_finish


class FinishHandler(Node):
    """Detect the finish line and estimate its distance to the axle."""

    def __init__(self):
        super().__init__('finish_handler')

        self.declare_parameter('detection_threshold', 0.75)
        self.declare_parameter('crossing_distance', 0.10)
        self.declare_parameter('finish_tolerance', 0.02)

        self.detection_threshold = float(
            self.get_parameter('detection_threshold').value
        )

        self.crossing_distance = float(
            self.get_parameter('crossing_distance').value
        )

        self.finish_tolerance = float(
            self.get_parameter('finish_tolerance').value
        )

        self.bridge = CvBridge()

        self.enabled = False
        self.finished = False
        self.state = 'WAITING'

        self.projector = None

        self.latest_odom_pose = None
        self.latest_image = None
        self.latest_image_odom = None

        self.latest_finish_score = 0.0
        self.latest_finish_distance = None

        self.last_image_time = None
        self.last_odom_time = None

        self.image_lock = threading.Lock()
        self.image_event = threading.Event()

        sensor_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        status_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.status_publisher = self.create_publisher(
            String,
            '/mission/finish/status',
            status_qos,
        )

        self.enable_subscription = self.create_subscription(
            Bool,
            '/mission/finish/enable',
            self.enable_callback,
            10,
        )

        self.image_subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            sensor_qos,
        )

        self.camera_info_subscription = self.create_subscription(
            CameraInfo,
            '/camera/camera_info',
            self.camera_info_callback,
            sensor_qos,
        )

        self.odom_subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            sensor_qos,
        )

        self.detector_thread = threading.Thread(
            target=self.detector_loop,
            daemon=True,
        )
        self.detector_thread.start()

        self.publish_state('WAITING')
        self.get_logger().info('Finish handler started.')

    def publish_state(self, state):
        if self.finished and state != 'DONE':
            return

        self.state = state

        message = String()
        message.data = state
        self.status_publisher.publish(message)

        self.get_logger().info(
            f'Finish state: {state}'
        )

    @staticmethod
    def get_yaw(orientation):
        """Extract yaw angle from an odometry quaternion."""

        x = orientation.x
        y = orientation.y
        z = orientation.z
        w = orientation.w

        return math.atan2(
            2.0 * (w * z + x * y),
            1.0 - 2.0 * (y * y + z * z),
        )

    def enable_callback(self, message):
        if self.finished:
            return

        self.enabled = message.data

        if not self.enabled:
            self.latest_finish_score = 0.0
            self.latest_finish_distance = None
            self.publish_state('WAITING')
            return

        self.get_logger().info(
            'Finish detection enabled.'
        )

    def camera_info_callback(self, message):
        if message.width != 640 or message.height != 480:
            self.get_logger().warning(
                f'Unexpected camera resolution: '
                f'{message.width}x{message.height}'
            )
            return

        if message.k[0] <= 0 or message.k[4] <= 0:
            self.get_logger().warning(
                'Invalid camera intrinsic matrix.'
            )
            return

        try:
            self.projector = FinishProjector(message)

            self.get_logger().info(
                'Camera projection initialized.'
            )

        except (ValueError, cv2.error) as exc:
            self.projector = None

            self.get_logger().error(
                f'Camera projection initialization failed: {exc}'
            )

    def image_callback(self, message):
        self.last_image_time = time.monotonic()

        if not self.enabled or self.finished:
            return

        try:
            image = self.bridge.imgmsg_to_cv2(
                message,
                'bgr8',
            )

        except CvBridgeError as exc:
            self.get_logger().error(
                f'Camera conversion failed: {exc}',
                throttle_duration_sec=2.0,
            )
            return

        with self.image_lock:
            self.latest_image = image

            self.latest_image_odom = (
                self.latest_odom_pose
            )

            self.image_event.set()

    def estimate_finish_distance(self, line_points, projector):
        """Estimate finish distance at the robot's centerline."""

        ground_points = []

        for pixel_x, pixel_y in line_points:
            point = projector.pixel_to_ground(
                pixel_x,
                pixel_y,
            )

            if point is not None:
                forward, left = point
                ground_points.append((left, forward))

        if len(ground_points) < 3:
            return None

        ground_points = np.asarray(
            ground_points,
            dtype=np.float64,
        )

        left_values = ground_points[:, 0]
        forward_values = ground_points[:, 1]

        if np.ptp(left_values) < 0.15:
            return None

        coefficients = np.polyfit(
            left_values,
            forward_values,
            1,
        )

        # Distance where the fitted finish line crosses left = 0.
        return float(coefficients[1])

    def update_state(self, distance):
        if distance > self.crossing_distance:
            if self.state != 'APPROACHING':
                self.publish_state('APPROACHING')

        elif distance > self.finish_tolerance:
            if self.state != 'CROSSING':
                self.publish_state('CROSSING')

        else:
            self.finished = True
            self.publish_state('DONE')

    def detector_loop(self):
        while rclpy.ok():
            if not self.image_event.wait(timeout=0.1):
                continue

            with self.image_lock:
                self.image_event.clear()

                image = (
                    self.latest_image.copy()
                    if self.latest_image is not None
                    else None
                )

                capture_odom = self.latest_image_odom

            if image is None:
                continue

            if capture_odom is None:
                continue

            try:
                result = detect_finish(image)

                score = float(result['score'])
                line_points = result['line_points']

                self.latest_finish_score = score

                if score < self.detection_threshold:
                    continue

                projector = self.projector

                if projector is None:
                    self.get_logger().warning(
                        'Finish detected, but camera projection '
                        'is not initialized.',
                        throttle_duration_sec=2.0,
                    )
                    continue

                measured_distance = (
                    self.estimate_finish_distance(
                        line_points,
                        projector,
                    )
                )

                if measured_distance is None:
                    self.get_logger().warning(
                        'Could not estimate finish distance.',
                        throttle_duration_sec=2.0,
                    )
                    continue

                current_odom = self.latest_odom_pose

                if current_odom is None:
                    continue

                capture_x, capture_y, capture_yaw = capture_odom
                current_x, current_y, _ = current_odom

                dx = current_x - capture_x
                dy = current_y - capture_y

                travelled_forward = (
                    dx * math.cos(capture_yaw)
                    + dy * math.sin(capture_yaw)
                )

                current_distance = (
                    measured_distance - travelled_forward
                )

                self.latest_finish_distance = current_distance

                self.get_logger().info(
                    f'Finish score={score:.2f}, '
                    f'distance={current_distance:.3f} m'
                )

                if self.enabled and not self.finished:
                    self.update_state(current_distance)

            except Exception as exc:
                self.get_logger().error(
                    f'Finish detection failed: {exc}'
                )

    def odom_callback(self, message):
        self.last_odom_time = time.monotonic()

        position = message.pose.pose.position
        orientation = message.pose.pose.orientation

        self.latest_odom_pose = (
            position.x,
            position.y,
            self.get_yaw(orientation),
        )


def main(args=None):
    rclpy.init(args=args)
    node = FinishHandler()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

