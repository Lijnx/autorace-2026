import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image


class PerceptionDashboard(Node):

    def __init__(self):
        super().__init__('perception_dashboard')

        self.declare_parameter('lidar_topic', '/perception/lidar_view')
        self.declare_parameter('camera_topic', '/lane/debug')
        self.declare_parameter('dashboard_topic', '/perception/dashboard')
        self.declare_parameter('panel_height', 600)
        self.declare_parameter('max_image_age', 1.0)

        lidar_topic = self.get_parameter('lidar_topic').value
        camera_topic = self.get_parameter('camera_topic').value
        dashboard_topic = self.get_parameter('dashboard_topic').value

        self.panel_height = int(
            self.get_parameter('panel_height').value
        )
        self.max_image_age = float(
            self.get_parameter('max_image_age').value
        )

        self.lidar_image = None
        self.camera_image = None

        self.lidar_time = None
        self.camera_time = None

        self.lidar_sub = self.create_subscription(
            Image,
            lidar_topic,
            self.on_lidar,
            qos_profile_sensor_data
        )

        self.camera_sub = self.create_subscription(
            Image,
            camera_topic,
            self.on_camera,
            qos_profile_sensor_data
        )

        self.publisher = self.create_publisher(
            Image,
            dashboard_topic,
            10
        )

        self.timer = self.create_timer(0.1, self.publish_dashboard)

        self.get_logger().info('Perception dashboard started')
        self.get_logger().info(f'LiDAR input: {lidar_topic}')
        self.get_logger().info(f'Camera input: {camera_topic}')
        self.get_logger().info(f'Output: {dashboard_topic}')

    def image_to_bgr(self, msg):
        encoding = msg.encoding.lower()

        if encoding not in ('rgb8', 'bgr8', 'mono8'):
            self.get_logger().warning(
                f'Unsupported image encoding: {msg.encoding}'
            )
            return None

        data = np.frombuffer(msg.data, dtype=np.uint8)

        if encoding == 'mono8':
            expected = msg.height * msg.width

            if data.size < expected:
                return None

            image = data[:expected].reshape(
                msg.height,
                msg.width
            )

            return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

        expected = msg.height * msg.width * 3

        if data.size < expected:
            return None

        image = data[:expected].reshape(
            msg.height,
            msg.width,
            3
        )

        if encoding == 'rgb8':
            return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

        return image.copy()

    def on_lidar(self, msg):
        image = self.image_to_bgr(msg)

        if image is not None:
            self.lidar_image = image
            self.lidar_time = time.monotonic()

    def on_camera(self, msg):
        image = self.image_to_bgr(msg)

        if image is not None:
            self.camera_image = image
            self.camera_time = time.monotonic()

    def resize_panel(self, image):
        height, width = image.shape[:2]

        if height <= 0 or width <= 0:
            return None

        scale = self.panel_height / height

        new_width = max(1, int(width * scale))

        return cv2.resize(
            image,
            (new_width, self.panel_height),
            interpolation=cv2.INTER_AREA
        )

    def add_header(self, image, title, status):
        result = image.copy()

        cv2.rectangle(
            result,
            (0, 0),
            (result.shape[1], 38),
            (25, 25, 25),
            -1
        )

        cv2.putText(
            result,
            title,
            (12, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2,
            cv2.LINE_AA
        )

        color = (80, 220, 80) if status == 'LIVE' else (0, 100, 255)

        cv2.putText(
            result,
            status,
            (result.shape[1] - 95, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
            cv2.LINE_AA
        )

        return result

    def placeholder(self, title, message):
        image = np.zeros(
            (self.panel_height, 600, 3),
            dtype=np.uint8
        )

        cv2.putText(
            image,
            title,
            (20, 45),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 255),
            2
        )

        cv2.putText(
            image,
            message,
            (20, self.panel_height // 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 180, 255),
            1
        )

        return image

    def publish_dashboard(self):
        now = time.monotonic()

        lidar_live = (
            self.lidar_image is not None
            and self.lidar_time is not None
            and now - self.lidar_time <= self.max_image_age
        )

        camera_live = (
            self.camera_image is not None
            and self.camera_time is not None
            and now - self.camera_time <= self.max_image_age
        )

        if lidar_live:
            lidar = self.resize_panel(self.lidar_image)
            lidar = self.add_header(lidar, 'LIDAR TOP VIEW', 'LIVE')
        else:
            lidar = self.placeholder(
                'LIDAR TOP VIEW',
                'Waiting for /perception/lidar_view'
            )

        if camera_live:
            camera = self.resize_panel(self.camera_image)
            camera = self.add_header(camera, 'CAMERA DEBUG', 'LIVE')
        else:
            camera = self.placeholder(
                'CAMERA DEBUG',
                'Waiting for /lane/debug'
            )

        target_height = self.panel_height

        if lidar.shape[0] != target_height:
            lidar = cv2.resize(
                lidar,
                (int(lidar.shape[1] * target_height / lidar.shape[0]),
                 target_height)
            )

        if camera.shape[0] != target_height:
            camera = cv2.resize(
                camera,
                (int(camera.shape[1] * target_height / camera.shape[0]),
                 target_height)
            )

        dashboard = np.hstack((lidar, camera))

        output = Image()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = 'perception_dashboard'
        output.height = dashboard.shape[0]
        output.width = dashboard.shape[1]
        output.encoding = 'bgr8'
        output.is_bigendian = 0
        output.step = dashboard.shape[1] * 3
        output.data = dashboard.tobytes()

        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)

    node = PerceptionDashboard()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
