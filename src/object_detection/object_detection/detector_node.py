import time

import cv2
import numpy as np

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from std_msgs.msg import String

from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)

# Backends are imported lazily so the robot does not need PyTorch.


class DetectorNode(Node):

    def __init__(self):
        super().__init__('detector_node')

        # --------------------------------------------------
        # Parameters
        # --------------------------------------------------

        self.declare_parameter('backend', 'pytorch')

        self.declare_parameter(
            'model_path',
            '/ws/models/best.pt',
        )

        self.declare_parameter(
            'camera_topic',
            '/camera/image_raw',
        )

        self.declare_parameter('device', 'auto')
        self.declare_parameter('confidence', 0.25)
        self.declare_parameter('image_size', 640)
        self.declare_parameter('max_fps', 5.0)
        self.declare_parameter('stale_timeout', 1.0)
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('validate_classes', True)
        self.declare_parameter('status_interval', 5.0)

        self.model_path = (
            self.get_parameter('model_path')
            .get_parameter_value()
            .string_value
        )

        self.camera_topic = (
            self.get_parameter('camera_topic')
            .get_parameter_value()
            .string_value
        )

        self.device = (
            self.get_parameter('device')
            .get_parameter_value()
            .string_value
        )

        self.confidence = (
            self.get_parameter('confidence')
            .get_parameter_value()
            .double_value
        )

        self.image_size = (
            self.get_parameter('image_size')
            .get_parameter_value()
            .integer_value
        )

        self.max_fps = (
            self.get_parameter('max_fps')
            .get_parameter_value()
            .double_value
        )

        self.stale_timeout = (
            self.get_parameter('stale_timeout')
            .get_parameter_value()
            .double_value
        )

        self.publish_debug = (
            self.get_parameter('publish_debug')
            .get_parameter_value()
            .bool_value
        )

        self.validate_classes = (
            self.get_parameter('validate_classes')
            .get_parameter_value()
            .bool_value
        )

        self.status_interval = (
            self.get_parameter('status_interval')
            .get_parameter_value()
            .double_value
        )

        if self.max_fps <= 0.0:
            raise ValueError('max_fps must be greater than zero')

        if self.stale_timeout <= 0.0:
            raise ValueError('stale_timeout must be greater than zero')

        self.frame_interval = 1.0 / self.max_fps

        # --------------------------------------------------
        # Runtime statistics
        # --------------------------------------------------

        self.last_frame_time = 0.0
        self.last_status_time = time.monotonic()

        self.frames_received = 0
        self.frames_processed = 0
        self.frames_skipped = 0

        self.total_inference_time = 0.0
        self.last_inference_time = 0.0

        self.last_detection_summary = 'none'

        self.get_logger().info('========================================')
        self.get_logger().info('AUTORACE YOLO DETECTOR')
        self.get_logger().info('========================================')

        self.get_logger().info(
            f'Model: {self.model_path}'
        )

        self.get_logger().info(
            f'Camera: {self.camera_topic}'
        )

        self.get_logger().info(
            f'Device: {self.device}'
        )

        self.get_logger().info(
            f'Confidence: {self.confidence}'
        )

        self.get_logger().info(
            f'Image size: {self.image_size}'
        )

        self.get_logger().info(
            f'Max FPS: {self.max_fps}'
        )

        # --------------------------------------------------
        # Load model
        # --------------------------------------------------

        self.backend_type = (
            self.get_parameter('backend')
            .get_parameter_value()
            .string_value
            .strip()
            .lower()
        )

        self.get_logger().info(
            f'Backend: {self.backend_type}'
        )

        self.get_logger().info('Loading detection backend...')

        if self.backend_type == 'pytorch':
            from object_detection.backends.pytorch_backend import (
                PyTorchBackend,
            )

            self.backend = PyTorchBackend(
                model_path=self.model_path,
                device=self.device,
                confidence=self.confidence,
                image_size=self.image_size,
                validate_classes=self.validate_classes,
            )

        elif self.backend_type == 'rknn':
            from object_detection.backends.rknn_backend import (
                RKNNBackend,
            )

            self.backend = RKNNBackend(
                model_path=self.model_path,
                confidence=self.confidence,
                image_size=self.image_size,
                validate_classes=self.validate_classes,
            )

        elif self.backend_type == 'opencv':
            from object_detection.backends.opencv_backend import (
                OpenCVBackend,
            )

            self.backend = OpenCVBackend()

        else:
            raise ValueError(
                f'Unsupported detection backend: {self.backend_type}. '
                'Expected "pytorch", "rknn" or "opencv".'
            )

        # --------------------------------------------------
        # Publishers
        # --------------------------------------------------

        self.detections_publisher = self.create_publisher(
            Detection2DArray,
            '/perception/detections',
            10,
        )

        self.status_publisher = self.create_publisher(
            String,
            '/perception/detector_status',
            10,
        )

        self.debug_publisher = None

        if self.publish_debug:
            self.debug_publisher = self.create_publisher(
                Image,
                '/perception/detection_debug',
                10,
            )

        # --------------------------------------------------
        # Camera subscriber
        # --------------------------------------------------

        self.camera_subscription = self.create_subscription(
            Image,
            self.camera_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )

        # --------------------------------------------------
        # Diagnostic timer
        # --------------------------------------------------

        self.status_timer = self.create_timer(
            self.status_interval,
            self.publish_status,
        )

        self.publish_status()

        self.get_logger().info(
            'Object detector initialized successfully'
        )

        self.get_logger().info(
            'Waiting for camera images...'
        )

    # ------------------------------------------------------
    # ROS Image -> OpenCV
    # ------------------------------------------------------

    def image_to_cv2(self, msg):
        encoding = msg.encoding.lower()

        supported_encodings = {
            'bgr8': (np.uint8, 3),
            'rgb8': (np.uint8, 3),
            'mono8': (np.uint8, 1),
        }

        if encoding not in supported_encodings:
            raise ValueError(
                f'Unsupported image encoding: {msg.encoding}'
            )

        dtype, channels = supported_encodings[encoding]

        bytes_per_pixel = np.dtype(dtype).itemsize * channels

        if msg.step < msg.width * bytes_per_pixel:
            raise ValueError(
                f'Invalid image step: {msg.step}'
            )

        image_data = np.frombuffer(
            msg.data,
            dtype=dtype,
        )

        expected_size = msg.step * msg.height

        if image_data.size < expected_size:
            raise ValueError(
                'Image data is smaller than the declared dimensions'
            )

        image_data = image_data[:expected_size]

        image = image_data.reshape(
            msg.height,
            msg.step,
        )

        image = image[
            :,
            :msg.width * bytes_per_pixel,
        ]

        if channels == 1:
            image = image.reshape(
                msg.height,
                msg.width,
            )
        else:
            image = image.reshape(
                msg.height,
                msg.width,
                channels,
            )

        if encoding == 'rgb8':
            image = cv2.cvtColor(
                image,
                cv2.COLOR_RGB2BGR,
            )

        elif encoding == 'mono8':
            image = cv2.cvtColor(
                image,
                cv2.COLOR_GRAY2BGR,
            )

        return image

    # ------------------------------------------------------
    # OpenCV -> ROS Image
    # ------------------------------------------------------

    def cv2_to_image(self, image, original_msg):
        msg = Image()

        msg.header = original_msg.header

        msg.height = image.shape[0]
        msg.width = image.shape[1]

        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3

        msg.data = image.tobytes()

        return msg

    # ------------------------------------------------------
    # Detection -> ROS Detection2D
    # ------------------------------------------------------

    def create_detection_message(self, detection):
        msg = Detection2D()

        x1 = detection['x1']
        y1 = detection['y1']
        x2 = detection['x2']
        y2 = detection['y2']

        center_x = (x1 + x2) / 2.0
        center_y = (y1 + y2) / 2.0

        msg.bbox.center.position.x = center_x
        msg.bbox.center.position.y = center_y
        msg.bbox.center.theta = 0.0

        msg.bbox.size_x = max(0.0, x2 - x1)
        msg.bbox.size_y = max(0.0, y2 - y1)

        hypothesis = ObjectHypothesisWithPose()

        hypothesis.hypothesis.class_id = str(
            detection['class_id']
        )

        hypothesis.hypothesis.score = float(
            detection['confidence']
        )

        msg.results.append(hypothesis)

        msg.id = detection['class_name']

        return msg

    # ------------------------------------------------------
    # Camera callback
    # ------------------------------------------------------

    def image_callback(self, msg):
        self.frames_received += 1

        current_time = time.monotonic()

        # Limit inference frequency.
        if (
            current_time - self.last_frame_time
            < self.frame_interval
        ):
            self.frames_skipped += 1
            return

        self.last_frame_time = current_time

        try:
            image = self.image_to_cv2(msg)

            if self.frames_processed == 0:
                self.get_logger().info(
                    f'First camera frame received: '
                    f'{image.shape[1]}x{image.shape[0]}, '
                    f'encoding={msg.encoding}'
                )

            detections, annotated_image, inference_time = (
                self.backend.predict(image)
            )

            # --------------------------------------------------
            # Publish Detection2DArray
            # --------------------------------------------------

            output = Detection2DArray()
            output.header = msg.header

            for detection in detections:
                output.detections.append(
                    self.create_detection_message(detection)
                )

            self.detections_publisher.publish(output)

            # --------------------------------------------------
            # Publish debug image
            # --------------------------------------------------

            if self.debug_publisher is not None:
                debug_msg = self.cv2_to_image(
                    annotated_image,
                    msg,
                )

                self.debug_publisher.publish(debug_msg)

            # --------------------------------------------------
            # Update statistics
            # --------------------------------------------------

            self.frames_processed += 1

            self.last_inference_time = inference_time

            self.total_inference_time += inference_time

            if detections:
                self.last_detection_summary = ', '.join(
                    (
                        f"{item['class_name']}:"
                        f"{item['confidence']:.2f}"
                    )
                    for item in detections
                )

                self.get_logger().info(
                    f'DETECTIONS: {self.last_detection_summary}'
                )
            else:
                self.last_detection_summary = 'none'

            if self.frames_processed == 1:
                self.get_logger().info(
                    'First inference completed successfully'
                )

        except Exception as error:
            self.get_logger().error(
                f'Image processing failed: {error}'
            )

    # ------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------

    def publish_status(self):
        now = time.monotonic()

        elapsed = now - self.last_status_time

        if elapsed <= 0:
            elapsed = 1.0

        average_inference = 0.0

        if self.frames_processed > 0:
            average_inference = (
                self.total_inference_time
                / self.frames_processed
            )

        camera_age = (
            now - self.last_frame_time
            if self.last_frame_time > 0
            else -1.0
        )

        camera_state = 'WAITING'

        if camera_age >= 0:
            if camera_age > self.stale_timeout:
                camera_state = 'STALE'
            else:
                camera_state = 'OK'

        status = (
            f'camera={camera_state}; '
            f'frames_received={self.frames_received}; '
            f'frames_processed={self.frames_processed}; '
            f'frames_skipped={self.frames_skipped}; '
            f'last_inference_ms={self.last_inference_time * 1000:.1f}; '
            f'avg_inference_ms={average_inference * 1000:.1f}; '
            f'last_detection={self.last_detection_summary}'
        )

        message = String()
        message.data = status

        self.status_publisher.publish(message)

        self.get_logger().info(
            f'STATUS: {status}'
        )

        self.last_status_time = now


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = DetectorNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as error:
        print(
            f'[FATAL] YOLO detector failed: {error}',
            flush=True,
        )

        raise

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
