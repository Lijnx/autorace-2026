import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan, Image


class LidarVisualizer(Node):

    UNKNOWN = 0
    FREE = 1
    OCCUPIED = 2

    def __init__(self):
        super().__init__('lidar_visualizer')

        self.declare_parameter('image_size', 600)
        self.declare_parameter('max_range', 12.0)
        self.declare_parameter('ray_step', 0.04)

        self.size = self.get_parameter('image_size').value
        self.max_range = self.get_parameter('max_range').value
        self.ray_step = self.get_parameter('ray_step').value

        self.center = self.size // 2
        self.scale = (self.size // 2 - 20) / self.max_range

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.publisher = self.create_publisher(
            Image,
            '/perception/lidar_view',
            qos_profile_sensor_data
        )

        self.get_logger().info('LiDAR Free Space Visualizer started')
        self.get_logger().info('Listening to /scan')
        self.get_logger().info(
            f'Map size: {self.size}x{self.size}, '
            f'range: {self.max_range} m'
        )

    def world_to_pixel(self, x, y):
        px = int(self.center - y * self.scale)
        py = int(self.center - x * self.scale)
        return px, py

    def set_pixel(self, pixels, x, y, color):
        if not (0 <= x < self.size and 0 <= y < self.size):
            return

        index = (y * self.size + x) * 3
        pixels[index:index + 3] = bytes(color)

    def draw_circle(self, pixels, radius, color):
        for angle in range(360):
            a = math.radians(angle)

            x = int(self.center + radius * math.cos(a))
            y = int(self.center + radius * math.sin(a))

            self.set_pixel(pixels, x, y, color)

    def draw_cross(self, pixels, x, y, color, radius=5):
        for offset in range(-radius, radius + 1):
            self.set_pixel(pixels, x + offset, y, color)
            self.set_pixel(pixels, x, y + offset, color)

    def mark_free(self, occupancy, x, y):
        if not (0 <= x < self.size and 0 <= y < self.size):
            return

        index = y * self.size + x

        # An obstacle return always has priority over free space.
        if occupancy[index] != self.OCCUPIED:
            occupancy[index] = self.FREE

    def mark_occupied(self, occupancy, x, y):
        if not (0 <= x < self.size and 0 <= y < self.size):
            return

        occupancy[y * self.size + x] = self.OCCUPIED

    def trace_ray(
        self,
        occupancy,
        angle,
        distance,
        hit_obstacle
    ):
        # LiDAR origin in base_footprint.
        origin_x = -0.130
        origin_y = 0.0

        # laser_frame is rotated by 180 degrees.
        direction_x = -math.cos(angle)
        direction_y = -math.sin(angle)

        end_x = origin_x + distance * direction_x
        end_y = origin_y + distance * direction_y

        steps = max(1, int(distance / self.ray_step))

        previous_pixel = None

        for step in range(steps):
            fraction = step / steps

            x = origin_x + fraction * (end_x - origin_x)
            y = origin_y + fraction * (end_y - origin_y)

            px, py = self.world_to_pixel(x, y)

            if previous_pixel != (px, py):
                self.mark_free(occupancy, px, py)
                previous_pixel = (px, py)

        if hit_obstacle:
            px, py = self.world_to_pixel(end_x, end_y)
            self.mark_occupied(occupancy, px, py)

    def scan_callback(self, scan):
        occupancy = bytearray(
            self.size * self.size
        )

        valid_hits = 0
        free_rays = 0
        invalid_rays = 0

        for i, distance in enumerate(scan.ranges):
            angle = scan.angle_min + i * scan.angle_increment

            # Positive infinity means no return:
            # the ray is clear up to the sensor/display limit.
            if math.isinf(distance) and distance > 0:
                ray_distance = min(
                    self.max_range,
                    scan.range_max
                )

                self.trace_ray(
                    occupancy,
                    angle,
                    ray_distance,
                    False
                )

                free_rays += 1
                continue

            # NaN, negative infinity and invalid ranges
            # are treated as unknown.
            if not math.isfinite(distance):
                invalid_rays += 1
                continue

            if distance < scan.range_min or distance > scan.range_max:
                invalid_rays += 1
                continue

            # A return outside the displayed map still
            # confirms free space inside the displayed range.
            if distance > self.max_range:
                self.trace_ray(
                    occupancy,
                    angle,
                    self.max_range,
                    False
                )

                free_rays += 1
                continue

            # A valid finite return marks an obstacle endpoint.
            self.trace_ray(
                occupancy,
                angle,
                distance,
                True
            )

            valid_hits += 1

        # Convert occupancy values into RGB image.
        pixels = bytearray(self.size * self.size * 3)

        unknown_color = (8, 8, 12)
        free_color = (25, 100, 40)
        occupied_color = (255, 45, 40)

        free_cells = 0
        occupied_cells = 0

        for index, value in enumerate(occupancy):
            pixel_index = index * 3

            if value == self.FREE:
                pixels[pixel_index:pixel_index + 3] = bytes(free_color)
                free_cells += 1

            elif value == self.OCCUPIED:
                pixels[pixel_index:pixel_index + 3] = bytes(occupied_color)
                occupied_cells += 1

            else:
                pixels[pixel_index:pixel_index + 3] = bytes(unknown_color)

        # Distance rings: 1, 2, 3... meters.
        for distance in range(1, int(self.max_range) + 1):
            self.draw_circle(
                pixels,
                int(distance * self.scale),
                (35, 35, 35)
            )

        # Robot coordinate axes.
        for i in range(self.size):
            self.set_pixel(
                pixels, i, self.center, (65, 65, 65)
            )
            self.set_pixel(
                pixels, self.center, i, (65, 65, 65)
            )

        # Robot position: base_footprint origin.
        self.draw_cross(
            pixels,
            self.center,
            self.center,
            (255, 255, 255),
            radius=7
        )

        # Forward direction marker.
        for offset in range(12, 31):
            self.set_pixel(
                pixels,
                self.center,
                self.center - offset,
                (255, 255, 255)
            )

        # LiDAR position: 13 cm behind robot origin.
        lidar_px, lidar_py = self.world_to_pixel(-0.130, 0.0)

        self.draw_cross(
            pixels,
            lidar_px,
            lidar_py,
            (50, 220, 255),
            radius=2
        )

        # Publish RGB image.
        image = Image()
        image.header = scan.header
        image.height = self.size
        image.width = self.size
        image.encoding = 'rgb8'
        image.is_bigendian = 0
        image.step = self.size * 3
        image.data = bytes(pixels)

        self.publisher.publish(image)

        self.get_logger().info(
            f'Hits: {valid_hits} | '
            f'Free rays: {free_rays} | '
            f'Invalid rays: {invalid_rays} | '
            f'Free cells: {free_cells} | '
            f'Occupied cells: {occupied_cells}',
            throttle_duration_sec=2.0
        )


def main(args=None):
    rclpy.init(args=args)

    node = LidarVisualizer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
