#!/usr/bin/env python3
"""Local trajectory planning inside camera lane boundaries using LiDAR."""

import math

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image


class TrajectoryPlanner(Node):

    def __init__(self):
        super().__init__('trajectory_planner')

        self.declare_parameter('lookahead', 0.76)
        self.declare_parameter('robot_radius', 0.13)
        self.declare_parameter('safety_margin', 0.04)
        self.declare_parameter('boundary_margin', 0.035)
        self.declare_parameter('min_lane_width', 0.42)
        self.declare_parameter('max_lane_width', 0.95)
        self.declare_parameter('max_offset', 0.24)
        self.declare_parameter('offset_step', 0.02)

        self.lookahead = float(self.get_parameter('lookahead').value)
        self.robot_radius = float(self.get_parameter('robot_radius').value)
        self.safety_margin = float(self.get_parameter('safety_margin').value)
        self.boundary_margin = float(self.get_parameter('boundary_margin').value)
        self.min_lane_width = float(self.get_parameter('min_lane_width').value)
        self.max_lane_width = float(self.get_parameter('max_lane_width').value)
        self.max_offset = float(self.get_parameter('max_offset').value)
        self.offset_step = float(self.get_parameter('offset_step').value)

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/perception/local_costmap',
            self.map_callback,
            10
        )

        self.path_pub = self.create_publisher(
            Path,
            '/perception/planned_path',
            10
        )

        self.view_pub = self.create_publisher(
            Image,
            '/perception/planner_view',
            10
        )

        self.previous_offset = 0.0
        self.lane_width = 0.72
        self.last_log = self.get_clock().now()

        self.get_logger().info(
            'Lane-constrained trajectory planner started'
        )

    def publish_empty_path(self, map_msg):
        path = Path()
        path.header = map_msg.header
        path.header.frame_id = 'base_footprint'
        self.path_pub.publish(path)

    def extract_corridor(self, grid, origin_x, origin_y, resolution):
        """Build corridor from two boundaries or a single visible boundary."""

        height, width = grid.shape
        xs = np.arange(0.28, self.lookahead + 0.001, 0.025)

        left = []
        right = []

        previous_left = 0.36
        previous_right = -0.36
        gap_count = 0

        def get_clusters(values):
            if len(values) < 3:
                return []

            values = np.sort(values)
            groups = np.split(
                values,
                np.where(np.diff(values) > 0.035)[0] + 1
            )

            return [
                float(np.median(group))
                for group in groups
                if len(group) >= 3
            ]

        def closest_cluster(clusters, previous):
            if not clusters:
                return None

            candidate = min(
                clusters,
                key=lambda value: abs(value - previous)
            )

            if abs(candidate - previous) > 0.26:
                return None

            return candidate

        for x in xs:
            col = int(round((x - origin_x) / resolution))
            c0 = max(0, col - 5)
            c1 = min(width, col + 6)

            if c0 >= c1:
                break

            rows, _ = np.where(grid[:, c0:c1] == 70)
            ys = origin_y + rows * resolution

            positive = ys[(ys > 0.04) & (ys < 0.90)]
            negative = ys[(ys < -0.04) & (ys > -0.90)]

            left_clusters = get_clusters(positive)
            right_clusters = get_clusters(negative)

            left_y = None
            right_y = None

            # Case 1: both boundaries are visible.
            if left_clusters and right_clusters:
                best_pair = None
                best_score = float("inf")

                for ly in left_clusters:
                    for ry in right_clusters:
                        lane_width = ly - ry

                        if not self.min_lane_width <= lane_width <= self.max_lane_width:
                            continue

                        if abs(ly - previous_left) > 0.26:
                            continue

                        if abs(ry - previous_right) > 0.26:
                            continue

                        score = (
                            abs(ly - previous_left)
                            + abs(ry - previous_right)
                            + 0.25 * abs(lane_width - self.lane_width)
                        )

                        if score < best_score:
                            best_score = score
                            best_pair = (ly, ry)

                if best_pair is not None:
                    left_y, right_y = best_pair

                    measured_width = left_y - right_y
                    self.lane_width = (
                        0.8 * self.lane_width
                        + 0.2 * measured_width
                    )

            # Case 2: only the left boundary is visible.
            if left_y is None and left_clusters and not right_clusters:
                left_y = closest_cluster(left_clusters, previous_left)

                if left_y is not None:
                    right_y = left_y - self.lane_width

            # Case 3: only the right boundary is visible.
            if right_y is None and right_clusters and not left_clusters:
                right_y = closest_cluster(right_clusters, previous_right)

                if right_y is not None:
                    left_y = right_y + self.lane_width

            # Case 4: a short gap where neither boundary is visible.
            if left_y is None or right_y is None:
                gap_count += 1

                if not left or gap_count > 2:
                    break

                # Continue the local boundary direction for at most 2 slices.
                if len(left) >= 2:
                    left_step = left[-1] - left[-2]
                    right_step = right[-1] - right[-2]
                else:
                    left_step = 0.0
                    right_step = 0.0

                left_y = left[-1] + left_step
                right_y = right[-1] + right_step

            else:
                gap_count = 0

            lane_width = left_y - right_y

            if not self.min_lane_width <= lane_width <= self.max_lane_width:
                break

            if not (-0.90 < right_y < left_y < 0.90):
                break

            left.append(float(left_y))
            right.append(float(right_y))

            previous_left = float(left_y)
            previous_right = float(right_y)

        if len(left) < 8:
            return None

        valid_xs = xs[:len(left)]

        return valid_xs, np.asarray(left), np.asarray(right)

    def interpolate_center(self, xs, left, right, x):
        center = 0.5 * (left + right)
        return float(np.interp(x, xs, center))

    def make_candidates(self, corridor):
        xs, left, right = corridor

        offsets = np.arange(
            -self.max_offset,
            self.max_offset + self.offset_step * 0.5,
            self.offset_step
        )

        candidates = []

        sample_x = np.linspace(xs[0], xs[-1], 55)

        for offset in offsets:
            points = []
            valid = True

            for x in sample_x:
                center = self.interpolate_center(
                    xs, left, right, x
                )

                # Smoothly introduce lateral displacement.
                t = max(0.0, min(1.0, x / self.lookahead))
                blend = t * t * (3.0 - 2.0 * t)

                y = center + offset * blend

                left_bound = float(np.interp(x, xs, left))
                right_bound = float(np.interp(x, xs, right))

                if y + self.robot_radius + self.boundary_margin >= left_bound:
                    valid = False
                    break

                if y - self.robot_radius - self.boundary_margin <= right_bound:
                    valid = False
                    break

                points.append((float(x), float(y)))

            if valid and len(points) == len(sample_x):
                candidates.append({
                    'offset': float(offset),
                    'points': points
                })

        return candidates

    def evaluate_candidates(
        self,
        candidates,
        grid,
        inflated,
        origin_x,
        origin_y,
        resolution
    ):
        height, width = grid.shape
        result = []

        # Compute clearance only once per costmap, not once per point.
        free_space = (1 - inflated).astype(np.uint8)
        clearance_map = cv2.distanceTransform(
            free_space,
            cv2.DIST_L2,
            5
        ) * resolution

        for candidate in candidates:
            collision = False
            unknown_cost = 0.0
            clearance_cost = 0.0

            for x, y in candidate['points']:
                col = int(round((x - origin_x) / resolution))
                row = int(round((y - origin_y) / resolution))

                if not (0 <= col < width and 0 <= row < height):
                    collision = True
                    break

                if inflated[row, col] != 0:
                    collision = True
                    break

                value = int(grid[row, col])

                if value < 0:
                    unknown_cost += 1.0

                clearance = float(clearance_map[row, col])
                clearance_cost += 1.0 / max(clearance, 0.025)

            if collision:
                continue

            offset = candidate['offset']

            score = (
                abs(offset) * 2.0
                + abs(offset - self.previous_offset) * 2.5
                + unknown_cost * 0.015
                + clearance_cost * 0.003
            )

            result.append({
                **candidate,
                'score': score
            })

        return result

    def make_view(
        self,
        grid,
        inflated,
        corridor,
        candidates,
        selected,
        origin_x,
        origin_y,
        resolution
    ):
        height, width = grid.shape
        image = np.zeros((height, width, 3), dtype=np.uint8)

        image[grid < 0] = (45, 45, 45)
        image[grid == 0] = (210, 210, 210)
        image[grid == 70] = (0, 220, 255)
        image[grid == 100] = (0, 0, 255)

        zone = (inflated > 0) & (grid != 100)
        image[zone] = (70, 70, 150)

        def pixel(x, y):
            col = int(round((x - origin_x) / resolution))
            row = int(round((y - origin_y) / resolution))
            return col, height - 1 - row

        if corridor is not None:
            xs, left, right = corridor

            left_points = np.array(
                [pixel(float(x), float(y)) for x, y in zip(xs, left)],
                dtype=np.int32
            )
            right_points = np.array(
                [pixel(float(x), float(y)) for x, y in zip(xs, right)],
                dtype=np.int32
            )

            cv2.polylines(
                image, [left_points], False, (255, 255, 0), 2
            )
            cv2.polylines(
                image, [right_points], False, (255, 255, 0), 2
            )

        for candidate in candidates:
            pts = np.array(
                [pixel(x, y) for x, y in candidate['points']],
                dtype=np.int32
            )
            cv2.polylines(image, [pts], False, (180, 120, 40), 1)

        if selected is not None:
            pts = np.array(
                [pixel(x, y) for x, y in selected['points']],
                dtype=np.int32
            )
            cv2.polylines(image, [pts], False, (0, 255, 0), 3)

        cv2.circle(image, pixel(0.0, 0.0), 5, (255, 255, 255), -1)

        return cv2.flip(image, 0)

    def publish_image(self, image, frame_id):
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id or 'base_footprint'
        msg.height = image.shape[0]
        msg.width = image.shape[1]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = image.shape[1] * 3
        msg.data = image.tobytes()
        self.view_pub.publish(msg)

    def publish_path(self, points, map_msg):
        path = Path()
        path.header = map_msg.header
        path.header.frame_id = 'base_footprint'

        for x, y in points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

        self.path_pub.publish(path)

    def map_callback(self, msg):
        width = msg.info.width
        height = msg.info.height
        resolution = float(msg.info.resolution)

        if width == 0 or height == 0 or resolution <= 0:
            self.publish_empty_path(msg)
            return

        grid = np.asarray(
            msg.data,
            dtype=np.int16
        ).reshape((height, width))

        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y

        obstacle_mask = (grid == 100).astype(np.uint8)

        radius_cells = max(
            1,
            int(math.ceil(
                (self.robot_radius + self.safety_margin) / resolution
            ))
        )

        kernel_size = radius_cells * 2 + 1
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (kernel_size, kernel_size)
        )

        inflated = cv2.dilate(obstacle_mask, kernel)

        corridor = self.extract_corridor(
            grid, origin_x, origin_y, resolution
        )

        if corridor is None:
            self.publish_empty_path(msg)
            self.publish_image(
                self.make_view(
                    grid, inflated, None, [], None,
                    origin_x, origin_y, resolution
                ),
                msg.header.frame_id
            )
            self.log_status('NO_RELIABLE_LANE_BOUNDARIES')
            return

        candidates = self.make_candidates(corridor)

        safe_candidates = self.evaluate_candidates(
            candidates,
            grid,
            inflated,
            origin_x,
            origin_y,
            resolution
        )

        selected = (
            min(safe_candidates, key=lambda item: item['score'])
            if safe_candidates else None
        )

        view = self.make_view(
            grid,
            inflated,
            corridor,
            safe_candidates,
            selected,
            origin_x,
            origin_y,
            resolution
        )

        self.publish_image(view, msg.header.frame_id)

        if selected is None:
            self.publish_empty_path(msg)
            self.log_status('NO_SAFE_TRAJECTORY')
            return

        self.previous_offset = selected['offset']

        self.publish_path(selected['points'], msg)

        self.log_status(
            f'PATH_OK offset={selected["offset"]:+.2f}m '
            f'candidates={len(safe_candidates)}'
        )

    def log_status(self, message):
        now = self.get_clock().now()

        if (now - self.last_log).nanoseconds >= 1_000_000_000:
            self.get_logger().info(message)
            self.last_log = now


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPlanner()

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
