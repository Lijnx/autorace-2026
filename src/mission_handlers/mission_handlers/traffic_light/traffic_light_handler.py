"""Independent traffic light recognition handler."""

import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

from mission_handlers.common.detection_utils import (
    get_best_detection,
    get_detection_confidence,
    is_camera_healthy,
)


class TrafficLightHandler(Node):
    """Recognize traffic light state without controlling robot movement."""

    def __init__(self):
        super().__init__('traffic_light_handler')

        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('green_frames_required', 3)
        self.declare_parameter('ambiguity_margin', 0.10)
        self.declare_parameter('detection_timeout', 1.5)
        self.declare_parameter('status_timeout', 7.0)

        self.min_confidence = float(
            self.get_parameter('min_confidence').value
        )
        self.green_frames_required = int(
            self.get_parameter('green_frames_required').value
        )
        self.ambiguity_margin = float(
            self.get_parameter('ambiguity_margin').value
        )
        self.detection_timeout = float(
            self.get_parameter('detection_timeout').value
        )
        self.status_timeout = float(
            self.get_parameter('status_timeout').value
        )

        self.green_frames = 0
        self.last_detection_time = None
        self.last_status_time = None
        self.detector_status = None
        self.current_state = None

        self.state_publisher = self.create_publisher(
            String,
            '/mission/traffic_light/status',
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

        self.detections_subscription = self.create_subscription(
            Detection2DArray,
            '/perception/detections',
            self.detections_callback,
            10,
        )

        self.status_subscription = self.create_subscription(
            String,
            '/perception/detector_status',
            self.status_callback,
            10,
        )

        self.check_timer = self.create_timer(
            0.2,
            self.check_data_freshness,
        )

        self.publish_state('WAITING')

        self.get_logger().info(
            'Traffic light handler started. '
            'Waiting for detector data.'
        )

    def publish_state(self, state):
        """Publish a state only when it changes."""
        if state == self.current_state:
            return

        self.current_state = state

        message = String()
        message.data = state

        self.state_publisher.publish(message)

        self.get_logger().info(
            f'Traffic light state: {state}'
        )

    def status_callback(self, message):
        """Receive detector health information."""
        self.detector_status = message
        self.last_status_time = time.monotonic()

        if not is_camera_healthy(message):
            self.green_frames = 0
            self.publish_state('CAMERA_UNAVAILABLE')

    def detector_is_healthy(self):
        """Check detector status and its freshness."""
        if self.detector_status is None:
            return False

        if self.last_status_time is None:
            return False

        status_age = time.monotonic() - self.last_status_time

        if status_age > self.status_timeout:
            return False

        return is_camera_healthy(self.detector_status)

    def classify_light(self, message):
        """Determine the most reliable traffic light color."""
        classes = (
            'traffic_light_red',
            'traffic_light_yellow',
            'traffic_light_green',
        )

        candidates = []

        for class_name in classes:
            detection = get_best_detection(
                message,
                class_name,
                self.min_confidence,
            )

            if detection is not None:
                candidates.append(
                    (
                        class_name,
                        get_detection_confidence(detection),
                    )
                )

        if not candidates:
            return 'UNKNOWN'

        candidates.sort(
            key=lambda item: item[1],
            reverse=True,
        )

        if len(candidates) > 1:
            confidence_difference = (
                candidates[0][1] - candidates[1][1]
            )

            if confidence_difference < self.ambiguity_margin:
                return 'UNKNOWN'

        return candidates[0][0].replace('traffic_light_', '').upper()

    def detections_callback(self, message):
        """Process one fresh YOLO inference result."""
        self.last_detection_time = time.monotonic()

        if not self.detector_is_healthy():
            self.green_frames = 0
            self.publish_state('CAMERA_UNAVAILABLE')
            return

        color = self.classify_light(message)

        if color == 'GREEN':
            self.green_frames += 1

            if self.green_frames >= self.green_frames_required:
                self.publish_state('GREEN_CONFIRMED')
            else:
                self.publish_state('GREEN_CANDIDATE')

            return

        self.green_frames = 0

        if color in ('RED', 'YELLOW'):
            self.publish_state(color)
        else:
            self.publish_state('UNKNOWN')

    def check_data_freshness(self):
        """Invalidate the result when detector data becomes stale."""
        if not self.detector_is_healthy():
            self.green_frames = 0
            self.publish_state('CAMERA_UNAVAILABLE')
            return

        if self.last_detection_time is None:
            return

        detection_age = (
            time.monotonic() - self.last_detection_time
        )

        if detection_age > self.detection_timeout:
            self.green_frames = 0
            self.publish_state('CAMERA_UNAVAILABLE')


def main(args=None):
    """Run the traffic light handler node."""
    rclpy.init(args=args)

    node = TrafficLightHandler()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
