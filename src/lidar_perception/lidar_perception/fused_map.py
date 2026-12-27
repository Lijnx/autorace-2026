import math

import cv2
import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, LaserScan, CameraInfo
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Quaternion
from ament_index_python.packages import get_package_share_directory

from lane_vision.vision import LaneDetector


class FusedMap(Node):

    def __init__(self):
        super().__init__('fused_map')

        self.declare_parameter('output_topic', '/perception/fused_map')
        self.declare_parameter('lidar_display_range', 1.0)
        self.declare_parameter('forward_range', 2.0)
        self.declare_parameter('side_range', 1.5)
        self.declare_parameter('pixels_per_meter', 200)
        self.declare_parameter('map_size', 600)
        self.declare_parameter('image_timeout', 1.0)

        self.output_topic = self.get_parameter('output_topic').value
        self.lidar_range = float(self.get_parameter('lidar_display_range').value)
        self.forward_range = float(self.get_parameter('forward_range').value)
        self.side_range = float(self.get_parameter('side_range').value)
        self.scale = int(self.get_parameter('pixels_per_meter').value)
        self.size = int(self.get_parameter('map_size').value)
        self.image_timeout = float(self.get_parameter('image_timeout').value)

        self.center = self.size // 2
        self.bottom = self.size - 20
        self.resolution = 1.0 / self.scale

        self.scan = None
        self.scan_time = None
        self.yellow_mask = None
        self.white_mask = None
        self.camera_time = None
        self.detector = None
        self.camera_ready = False

        self.load_camera_parameters()

        self.camera_info_sub = self.create_subscription(
            CameraInfo, '/camera/camera_info',
            self.on_camera_info, qos_profile_sensor_data
        )
        self.camera_sub = self.create_subscription(
            Image, '/camera/image_raw',
            self.on_camera, qos_profile_sensor_data
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan',
            self.on_scan, qos_profile_sensor_data
        )

        self.publisher = self.create_publisher(Image, self.output_topic, 10)
        self.costmap_publisher = self.create_publisher(
            OccupancyGrid, '/perception/local_costmap', 10
        )

        self.timer = self.create_timer(0.1, self.publish_map)

        self.get_logger().info('Camera + LiDAR fused map started')
        self.get_logger().info(f'Image output: {self.output_topic}')
        self.get_logger().info('Costmap output: /perception/local_costmap')

    def load_camera_parameters(self):
        package_path = get_package_share_directory('lane_vision')
        with open(package_path + '/config/lane.yaml', 'r') as file:
            config = yaml.safe_load(file)
        self.camera_params = config['lane_follower']['ros__parameters']

    def on_camera_info(self, msg):
        if self.detector is not None:
            return
        if not (msg.k[0] > 0 and msg.k[4] > 0):
            return

        self.detector = LaneDetector(
            np.asarray(msg.k, dtype=np.float64).reshape(3, 3),
            np.asarray(msg.d, dtype=np.float64),
            self.camera_params
        )
        self.get_logger().info('Camera geometry initialized')

    def image_to_bgr(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return None

        channels = 3
        row_size = msg.width * channels
        data = np.frombuffer(msg.data, dtype=np.uint8)

        if msg.step < row_size or data.size < msg.step * msg.height:
            return None

        image = data[:msg.step * msg.height].reshape(
            msg.height, msg.step
        )[:, :row_size].reshape(
            msg.height, msg.width, channels
        )

        if msg.encoding == 'rgb8':
            return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        return image.copy()

    def on_camera(self, msg):
        if self.detector is None:
            return

        bgr = self.image_to_bgr(msg)
        if bgr is None:
            return

        try:
            observation = self.detector.detect(bgr)
            self.yellow_mask = observation.yellow.copy()
            self.white_mask = observation.white.copy()
            self.camera_time = Time.from_msg(msg.header.stamp).nanoseconds*1e-9
            self.camera_ready = True
        except Exception as error:
            self.get_logger().warning(f'Camera processing error: {error}')

    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = Time.from_msg(msg.header.stamp).nanoseconds*1e-9

    def world_to_pixel(self, x, y):
        px = int(self.center - y * self.scale)
        py = int(self.bottom - x * self.scale)
        return px, py

    def inside_map(self, px, py):
        return 0 <= px < self.size and 0 <= py < self.size

    def draw_grid(self, image):
        for distance in np.arange(0.25, self.forward_range + 0.01, 0.25):
            _, py = self.world_to_pixel(distance, 0.0)
            cv2.line(image, (0, py), (self.size - 1, py), (42, 42, 42), 1)
            cv2.putText(
                image, f'{distance:.2f}m',
                (self.center + 5, py - 3),
                cv2.FONT_HERSHEY_SIMPLEX, 0.32, (110, 110, 110), 1
            )

        for lateral in np.arange(-self.side_range, self.side_range + 0.01, 0.25):
            px, _ = self.world_to_pixel(0.0, lateral)
            cv2.line(image, (px, 0), (px, self.size - 1), (35, 35, 35), 1)

        cv2.line(
            image, (self.center, 0),
            (self.center, self.size - 1), (80, 80, 80), 1
        )

    def draw_robot(self, image):
        px, py = self.world_to_pixel(0.0, 0.0)
        polygon = np.array([
            [px, py - 18],
            [px - 12, py + 12],
            [px + 12, py + 12]
        ], dtype=np.int32)
        cv2.fillPoly(image, [polygon], (255, 255, 255))
        cv2.circle(image, (px, py), 3, (0, 0, 0), -1)

    def camera_points(self):
        points = []
        if self.yellow_mask is None or self.white_mask is None:
            return points

        near, far, side = self.camera_params['roi_m']

        for mask in (self.yellow_mask, self.white_mask):
            rows, cols = np.where(mask > 0)
            for row, col in zip(rows[::2], cols[::2]):
                x = far - row / self.detector.SCALE
                y = side - col / self.detector.SCALE
                if 0.0 <= x <= self.forward_range and abs(y) <= self.side_range:
                    points.append((x, y))

        return points

    def draw_camera_boundaries(self, image):
        if self.yellow_mask is None or self.white_mask is None:
            return

        near, far, side = self.camera_params['roi_m']

        for mask, color in (
            (self.yellow_mask, (0, 220, 255)),
            (self.white_mask, (245, 245, 245))
        ):
            rows, cols = np.where(mask > 0)
            for row, col in zip(rows[::2], cols[::2]):
                x = far - row / self.detector.SCALE
                y = side - col / self.detector.SCALE

                if x < 0.0 or x > self.forward_range or abs(y) > self.side_range:
                    continue

                px, py = self.world_to_pixel(x, y)
                if self.inside_map(px, py):
                    image[py, px] = color

    def lidar_points(self):
        hits = []
        free = []

        if self.scan is None:
            return hits, free

        scan = self.scan
        origin_x = -0.130
        origin_y = 0.0
        angle = scan.angle_min

        for distance in scan.ranges:
            if np.isfinite(distance) and distance >= scan.range_min:
                ray_length = min(float(distance), self.lidar_range)
                is_hit = distance <= min(scan.range_max, self.lidar_range)
            elif np.isposinf(distance):
                ray_length = self.lidar_range
                is_hit = False
            else:
                angle += scan.angle_increment
                continue

            end_x = origin_x - ray_length * math.cos(angle)
            end_y = origin_y - ray_length * math.sin(angle)

            if is_hit:
                hits.append((end_x, end_y))
            else:
                free.append((end_x, end_y))

            angle += scan.angle_increment

        return hits, free

    def draw_lidar(self, image):
        if self.scan is None:
            return

        hits, free = self.lidar_points()
        origin = self.world_to_pixel(-0.130, 0.0)

        for x, y in free:
            endpoint = self.world_to_pixel(x, y)
            cv2.line(image, origin, endpoint, (35, 85, 35), 1)

        for x, y in hits:
            endpoint = self.world_to_pixel(x, y)
            cv2.line(image, origin, endpoint, (35, 85, 35), 1)
            if self.inside_map(*endpoint):
                cv2.circle(image, endpoint, 3, (30, 30, 255), -1)

    def publish_costmap(self, scan_live, camera_live):
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'base_footprint'

        grid.info.resolution = self.resolution
        grid.info.width = self.size
        grid.info.height = self.size

        grid.info.origin.position.x = (self.bottom - (self.size - 1)) / self.scale
        grid.info.origin.position.y = -self.center / self.scale
        grid.info.origin.position.z = 0.0
        grid.info.origin.orientation.w = 1.0

        data = np.full((self.size, self.size), -1, dtype=np.int8)

        # Grid columns represent forward X; rows represent left Y.
        # This is the standard OccupancyGrid orientation.
        if scan_live:
            hits, free = self.lidar_points()

            for x, y in free:
                self.mark_ray(data, x, y, 0)

            for x, y in hits:
                self.mark_ray(data, x, y, 0)
                self.mark_cell(data, x, y, 100)

        if camera_live:
            for x, y in self.camera_points():
                self.mark_cell(data, x, y, 70)

        grid.data = data.flatten().tolist()
        self.costmap_publisher.publish(grid)

    def mark_cell(self, data, x, y, value):
        col = int(round((x - (self.bottom - (self.size - 1)) / self.scale) / self.resolution))
        row = int(round((y + self.center / self.scale) / self.resolution))

        if 0 <= row < self.size and 0 <= col < self.size:
            data[row, col] = max(int(data[row, col]), value) if data[row, col] >= 0 else value

    def mark_ray(self, data, end_x, end_y, value):
        origin_x = -0.130
        origin_y = 0.0
        distance = math.hypot(end_x - origin_x, end_y - origin_y)
        steps = max(1, int(distance / self.resolution))

        for index in range(steps):
            t = index / steps
            x = origin_x + (end_x - origin_x) * t
            y = origin_y + (end_y - origin_y) * t
            self.mark_cell(data, x, y, value)

    def publish_map(self):
        now = self.get_clock().now().nanoseconds*1e-9

        scan_live = (
            self.scan is not None
            and self.scan_time is not None
            and 0 <= now - self.scan_time <= self.image_timeout
        )
        camera_live = (
            self.camera_ready
            and self.camera_time is not None
            and 0 <= now - self.camera_time <= self.image_timeout
        )

        image = np.zeros((self.size, self.size, 3), dtype=np.uint8)

        self.draw_grid(image)
        if camera_live:
            self.draw_camera_boundaries(image)

        if scan_live:
            self.draw_lidar(image)

        self.draw_robot(image)

        cv2.rectangle(image, (0, 0), (self.size, 38), (25, 25, 25), -1)
        cv2.putText(
            image, 'CAMERA + LIDAR LOCAL MAP',
            (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
            0.55, (255, 255, 255), 1, cv2.LINE_AA
        )

        cv2.putText(
            image, f'LIDAR {"LIVE" if scan_live else "WAIT"}',
            (330, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
            (80, 220, 80) if scan_live else (0, 100, 255), 1
        )
        cv2.putText(
            image, f'CAMERA {"LIVE" if camera_live else "WAIT"}',
            (450, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
            (80, 220, 80) if camera_live else (0, 100, 255), 1
        )

        cv2.putText(
            image, 'YELLOW/WHITE: lane | RED: LiDAR obstacle',
            (10, self.size - 5), cv2.FONT_HERSHEY_SIMPLEX,
            0.34, (180, 180, 180), 1
        )

        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)

        output = Image()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = 'base_footprint'
        output.height = self.size
        output.width = self.size
        output.encoding = 'rgb8'
        output.is_bigendian = 0
        output.step = self.size * 3
        output.data = rgb.tobytes()

        self.publisher.publish(output)
        self.publish_costmap(scan_live, camera_live)


def main(args=None):
    rclpy.init(args=args)
    node = FusedMap()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
