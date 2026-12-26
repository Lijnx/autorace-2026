"""ROS 2 handler for stop-line detection."""

import time

import cv2
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from mission_handlers.stop_line.stop_line_detector import detect_stop_line


class StopLineHandler(Node):
    """Detects the barrier stop line without controlling robot movement."""

    def __init__(self):
        super().__init__('stop_line_handler')

        self.declare_parameter('stop_threshold', 0.72)
        self.declare_parameter('frames_required', 3)
        self.declare_parameter('image_timeout', 1.0)

        self.stop_threshold = float(self.get_parameter('stop_threshold').value)
        self.frames_required = int(self.get_parameter('frames_required').value)
        self.image_timeout = float(self.get_parameter('image_timeout').value)

        self.bridge = CvBridge()
        self.last_image_time = time.monotonic()
        self.enabled = False

        self.candidate_frames = 0
        self.stop_frames = 0
        self.finished_stop = False
        self.current_state = None

        self.state_publisher = self.create_publisher(
            String,
            '/mission/stop_line/status',
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

        self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Bool,
            '/mission/stop_line/enable',
            self.enable_callback,
            10,
        )

        self.create_timer(0.2, self.check_camera_timeout)
        self.publish_state('WAITING')

        self.get_logger().info(
            'Stop line handler started; detection is disabled until mission enables it.'
        )

    def publish_state(self, state):
        if state == self.current_state:
            return

        self.current_state = state
        self.state_publisher.publish(String(data=state))
        self.get_logger().info(f'Stop line state: {state}')

    def reset_candidates(self):
        self.candidate_frames = 0
        self.stop_frames = 0

    def enable_callback(self, message):
        enabled = bool(message.data)

        if enabled == self.enabled:
            return

        self.enabled = enabled
        self.finished_stop = False
        self.reset_candidates()
        self.publish_state('WAITING')

        self.get_logger().info(
            f'Stop-line detection {"enabled" if enabled else "disabled"}'
        )

    def image_callback(self, message):
        self.last_image_time = time.monotonic()

        if not self.enabled or self.finished_stop:
            return

        try:
            image = self.bridge.imgmsg_to_cv2(message, 'bgr8')
        except CvBridgeError as exc:
            self.reset_candidates()
            self.get_logger().error(f'Camera conversion failed: {exc}')
            return

        try:
            result = detect_stop_line(image, self.stop_threshold)
        except cv2.error as exc:
            self.reset_candidates()
            self.get_logger().error(f'Stop-line detection failed: {exc}')
            return

        if result is None:
            self.reset_candidates()
            self.publish_state('WAITING')
            return

        self.candidate_frames += 1

        if result['stop']:
            self.stop_frames += 1
        else:
            self.stop_frames = 0

        if self.stop_frames >= self.frames_required:
            self.finished_stop = True
            self.publish_state('STOP')
            self.get_logger().warning('Stop line reached. STOP state latched.')
            return

        if self.candidate_frames >= self.frames_required:
            self.publish_state('APPROACHING')
        else:
            self.publish_state('WAITING')

    def check_camera_timeout(self):
        if not self.enabled or self.finished_stop:
            return

        image_age = time.monotonic() - self.last_image_time

        if image_age > self.image_timeout:
            self.reset_candidates()
            self.publish_state('CAMERA_UNAVAILABLE')


def main(args=None):
    rclpy.init(args=args)
    node = StopLineHandler()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
