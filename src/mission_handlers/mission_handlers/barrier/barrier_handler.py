"""Independent barrier recognition handler."""

import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

from mission_handlers.common.detection_utils import (
    get_detections_by_class,
    is_camera_healthy,
)


class BarrierHandler(Node):
    """Recognize barrier state without controlling robot movement."""

    def __init__(self):
        super().__init__('barrier_handler')

        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('frames_required', 3)
        self.declare_parameter('detection_timeout', 1.5)
        self.declare_parameter('status_timeout', 7.0)

        self.min_confidence = float(self.get_parameter('min_confidence').value)
        self.frames_required = int(self.get_parameter('frames_required').value)
        self.detection_timeout = float(self.get_parameter('detection_timeout').value)
        self.status_timeout = float(self.get_parameter('status_timeout').value)

        self.last_detection_time = None
        self.last_status_time = None
        self.detector_status = None

        self.candidate_state = None
        self.candidate_frames = 0
        self.current_state = None

        self.state_publisher = self.create_publisher(
            String,
            '/mission/barrier/status',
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

        self.check_timer = self.create_timer(0.2, self.check_data_freshness)

        self.publish_state('WAITING')
        self.get_logger().info('Barrier handler started.')

    def publish_state(self, state):
        if state == self.current_state:
            return

        self.current_state = state
        message = String()
        message.data = state
        self.state_publisher.publish(message)
        self.get_logger().info(f'Barrier state: {state}')

    def reset_candidate(self):
        self.candidate_state = None
        self.candidate_frames = 0

    def status_callback(self, message):
        self.detector_status = message
        self.last_status_time = time.monotonic()

        if not is_camera_healthy(message):
            self.reset_candidate()
            self.publish_state('CAMERA_UNAVAILABLE')

    def detector_is_healthy(self):
        if self.detector_status is None or self.last_status_time is None:
            return False

        if time.monotonic() - self.last_status_time > self.status_timeout:
            return False

        return is_camera_healthy(self.detector_status)

    def classify_barrier(self, message):
        opened = get_detections_by_class(
            message, 'barrier_open', self.min_confidence
        )
        closed = get_detections_by_class(
            message, 'barrier_closed', self.min_confidence
        )

        if opened and closed:
            return 'UNKNOWN'
        if opened:
            return 'OPEN'
        if closed:
            return 'CLOSED'

        return 'UNKNOWN'

    def detections_callback(self, message):
        self.last_detection_time = time.monotonic()

        if not self.detector_is_healthy():
            self.reset_candidate()
            self.publish_state('CAMERA_UNAVAILABLE')
            return

        state = self.classify_barrier(message)

        if state == 'UNKNOWN':
            self.reset_candidate()
            self.publish_state('UNKNOWN')
            return

        if state == self.candidate_state:
            self.candidate_frames += 1
        else:
            self.candidate_state = state
            self.candidate_frames = 1

        if self.candidate_frames >= self.frames_required:
            self.publish_state(state)
        else:
            self.publish_state('UNKNOWN')

    def check_data_freshness(self):
        if not self.detector_is_healthy():
            self.reset_candidate()
            self.publish_state('CAMERA_UNAVAILABLE')
            return

        if self.last_detection_time is None:
            return

        if time.monotonic() - self.last_detection_time > self.detection_timeout:
            self.reset_candidate()
            self.publish_state('UNKNOWN')


def main(args=None):
    rclpy.init(args=args)
    node = BarrierHandler()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
