import math
from typing import Optional, Tuple

from geometry_msgs.msg import PoseStamped, TwistStamped
from motion_control.kinematics import (
    evaluate_watchdog_and_mode,
    ramp_value,
    WatchdogConfig,
)
from nav_msgs.msg import Odometry

import rclpy

from rclpy.node import Node

from std_msgs.msg import Bool, String

from visualization_msgs.msg import Marker, MarkerArray


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class MotionControlNode(Node):

    def __init__(self) -> None:
        super().__init__('motion_control_node')

        self.declare_parameter('max_speed', 0.8)
        self.declare_parameter('max_angular_speed', 1.5)
        self.declare_parameter('lookahead_distance', 0.5)
        self.declare_parameter('accel_limit', 0.5)  # м/с^2
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('brake_hold_sec', 1.0)
        self.declare_parameter('park_hold_sec', 2.0)

        self.cfg = WatchdogConfig()

        # Состояние
        self.robot_xy_yaw: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_odom_xy: Optional[Tuple[float, float]] = None
        self.last_odom_sec: Optional[float] = None

        self.target_xy: Optional[Tuple[float, float]] = None
        self.last_target_sec: Optional[float] = None

        self.raw_v = 0.0
        self.raw_omega = 0.0
        self.last_cmd_raw_sec: Optional[float] = None

        self.emergency_stop = False
        self.mode = 'FOLLOW_TARGET'
        self.zone_target_xy: Optional[Tuple[float, float]] = None
        self.hold_start_sec: Optional[float] = None
        self.hold_reported = False

        self.current_v = 0.0
        self.current_omega = 0.0

        # Подписки (контракт из плана)
        self.create_subscription(
            PoseStamped, '/perception/target_pose', self.target_callback, 10
        )
        self.create_subscription(
            TwistStamped, '/state_machine/cmd_vel_raw', self.cmd_raw_callback, 10
        )
        self.create_subscription(Odometry, '/odom', self.odom_callback, 30)
        self.create_subscription(
            Bool, '/safety/emergency_stop', self.emergency_callback, 10
        )
        self.create_subscription(
            String, '/state_machine/mode', self.mode_callback, 10
        )

        # Публикации
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/motion_control/status', 10)
        self.markers_pub = self.create_publisher(
            MarkerArray, '/control/debug_markers', 10
        )

        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.dt = 1.0 / max(rate_hz, 1.0)
        self.timer = self.create_timer(self.dt, self.timer_callback)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def target_callback(self, msg: PoseStamped) -> None:
        self.target_xy = (msg.pose.position.x, msg.pose.position.y)
        self.last_target_sec = self._now_sec()

    def cmd_raw_callback(self, msg: TwistStamped) -> None:
        self.raw_v = float(msg.twist.linear.x)
        self.raw_omega = float(msg.twist.angular.z)
        self.last_cmd_raw_sec = self._now_sec()

    def mode_callback(self, msg: String) -> None:
        new_mode = msg.data.strip().upper()
        if new_mode != self.mode:
            self.mode = new_mode
            self.hold_start_sec = None
            self.hold_reported = False
            if self.mode in ('BRAKE_ZONE', 'PARK', 'BARRIER'):
                self.zone_target_xy = self.target_xy

    def odom_callback(self, msg: Odometry) -> None:
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        now_s = self._now_sec()

        if self.last_odom_xy is not None and self.last_odom_sec is not None:
            dt = now_s - self.last_odom_sec
            jump = math.hypot(x - self.last_odom_xy[0], y - self.last_odom_xy[1])
            if dt <= 0.25 and jump > self.cfg.odom_jump_threshold_m:
                self.get_logger().warning(f'Ignored odom jump: {jump:.2f} m')
                return

        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.robot_xy_yaw = (x, y, yaw)
        self.last_odom_xy = (x, y)
        self.last_odom_sec = now_s

    def emergency_callback(self, msg: Bool) -> None:
        self.emergency_stop = bool(msg.data)

    def _mode_speed_cap(self) -> Optional[float]:
        if self.mode == 'PARK':
            return 0.2
        if self.mode == 'BARRIER':
            return 0.3
        if self.mode == 'BRAKE_ZONE':
            return 0.8
        return None

    def timer_callback(self) -> None:
        now_s = self._now_sec()
        max_speed = float(self.get_parameter('max_speed').value)
        max_omega = float(self.get_parameter('max_angular_speed').value)
        lookahead = float(self.get_parameter('lookahead_distance').value)
        accel_limit = float(self.get_parameter('accel_limit').value)

        decision = evaluate_watchdog_and_mode(
            now_sec=now_s,
            emergency_stop=self.emergency_stop,
            mode=self.mode,
            last_cmd_raw_sec=self.last_cmd_raw_sec,
            raw_v=self.raw_v,
            raw_omega=self.raw_omega,
            last_target_sec=self.last_target_sec,
            target_xy=self.target_xy,
            robot_xy_yaw=self.robot_xy_yaw,
            cfg=self.cfg,
            max_speed=max_speed,
            max_angular_speed=max_omega,
            lookahead=lookahead,
            zone_target_xy=self.zone_target_xy,
            mode_max_speed=self._mode_speed_cap(),
        )

        if decision.reason == 'emergency_stop':
            self.current_v = 0.0
            self.current_omega = 0.0
        else:
            max_delta_v = accel_limit * self.dt
            self.current_v = ramp_value(self.current_v, decision.v, max_delta_v)
            self.current_omega = decision.omega

        self._handle_hold_completion(now_s, decision.reason)
        self._publish_cmd_vel(self.current_v, self.current_omega)
        self._publish_debug_markers()

    def _handle_hold_completion(self, now_s: float, reason: str) -> None:
        if reason != 'hold_zone':
            self.hold_start_sec = None
            return

        if self.hold_start_sec is None:
            self.hold_start_sec = now_s
            return

        elapsed = now_s - self.hold_start_sec
        if self.mode == 'BRAKE_ZONE' and not self.hold_reported:
            if elapsed >= float(self.get_parameter('brake_hold_sec').value):
                self.hold_reported = True
                self.status_pub.publish(String(data='BRAKE_COMPLETE'))
        elif self.mode == 'PARK' and not self.hold_reported:
            if elapsed >= float(self.get_parameter('park_hold_sec').value):
                self.hold_reported = True
                self.status_pub.publish(String(data='PARK_COMPLETE'))

    def _publish_cmd_vel(self, v: float, omega: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(omega)
        self.cmd_pub.publish(msg)

    def _publish_debug_markers(self) -> None:
        array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'motion_control'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.z = 0.5
        marker.scale.z = 0.15
        marker.color.a = 1.0
        marker.color.r = 0.2
        marker.color.g = 0.9
        marker.color.b = 0.2
        marker.text = f'{self.mode} v={self.current_v:.2f} w={self.current_omega:.2f}'
        array.markers.append(marker)
        self.markers_pub.publish(array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotionControlNode()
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
