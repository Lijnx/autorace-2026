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
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class MotionControlNode(Node):

    def __init__(self) -> None:
        super().__init__('motion_control_node')

        self.declare_parameter('max_speed', 0.40)
        self.declare_parameter('max_angular_speed', 1.25)
        self.declare_parameter('lookahead_distance', 0.5)
        self.declare_parameter('accel_limit', 0.5)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('brake_hold_sec', 1.0)
        self.declare_parameter('park_hold_sec', 2.0)
        self.declare_parameter('default_mode', 'HOLD')
        self.declare_parameter('odom_log_period_sec', 1.0)
        # accel/brake zone supervisor (odom-distance based)
        self.declare_parameter('accel_stop_enable', True)
        self.declare_parameter('accel_start_distance', 0.16)
        self.declare_parameter('accel_distance', 2.7)
        self.declare_parameter('accel_max_speed', 0.40)
        self.declare_parameter('accel_brake_radius', 0.5)
        self.declare_parameter('accel_stop_radius', 0.08)

        self.cfg = WatchdogConfig()

        self.robot_xy_yaw: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_odom_xy: Optional[Tuple[float, float]] = None
        self.last_odom_sec: Optional[float] = None
        self.start_xy: Optional[Tuple[float, float]] = None
        self.path_len = 0.0
        self.last_odom_log_sec = 0.0

        self.target_xy: Optional[Tuple[float, float]] = None
        self.last_target_sec: Optional[float] = None

        self.raw_v = 0.0
        self.raw_omega = 0.0
        self.last_cmd_raw_sec: Optional[float] = None

        self.emergency_stop = False
        self.mode = str(self.get_parameter('default_mode').value).strip().upper()

        self.accel_phase = 'accel'
        self.accel_hold_start: Optional[float] = None

        self.current_v = 0.0
        self.current_omega = 0.0

        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PoseStamped, '/perception/target_pose', self.target_callback, 10)
        self.create_subscription(TwistStamped, '/state_machine/cmd_vel_raw', self.cmd_raw_callback, be)
        self.create_subscription(Odometry, '/odom', self.odom_callback, be)
        self.create_subscription(Bool, '/safety/emergency_stop', self.emergency_callback, 10)
        self.create_subscription(String, '/state_machine/mode', self.mode_callback, 10)

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        status_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.status_pub = self.create_publisher(
            String,
            '/motion_control/status',
            status_qos,
        )
        self.markers_pub = self.create_publisher(MarkerArray, '/control/debug_markers', 10)

        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.dt = 1.0 / max(rate_hz, 1.0)
        self.timer = self.create_timer(self.dt, self.timer_callback)
        self.get_logger().info(f'motion_control started, mode={self.mode}')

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
            previous_mode = self.mode
            self.mode = new_mode

            # Start measuring the initial acceleration zone from first release.
            if (
                previous_mode == 'HOLD'
                and new_mode == 'RAW_CMD'
                and self.accel_phase != 'done'
            ):
                self.path_len = 0.0
                self.accel_hold_start = None
                self.accel_phase = 'accel'
                self.start_xy = self.last_odom_xy

                self.get_logger().info(
                    'Initial movement released: odometry path counter reset'
                )

    def odom_callback(self, msg: Odometry) -> None:
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        now_s = self._now_sec()

        if self.start_xy is None:
            self.start_xy = (x, y)

        if self.last_odom_xy is not None and self.last_odom_sec is not None:
            dt = now_s - self.last_odom_sec
            jump = math.hypot(x - self.last_odom_xy[0], y - self.last_odom_xy[1])
            if dt <= 0.25 and jump > self.cfg.odom_jump_threshold_m:
                self.get_logger().warning(f'Ignored odom jump: {jump:.2f} m')
                return
            if dt <= 0.25:
                self.path_len += jump

        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.robot_xy_yaw = (x, y, yaw)
        self.last_odom_xy = (x, y)
        self.last_odom_sec = now_s

    def emergency_callback(self, msg: Bool) -> None:
        self.emergency_stop = bool(msg.data)

    def _log_odom(self, now_s: float) -> None:
        period = float(self.get_parameter('odom_log_period_sec').value)
        if now_s - self.last_odom_log_sec < period or self.start_xy is None:
            return
        self.last_odom_log_sec = now_s
        x, y, _ = self.robot_xy_yaw
        disp = math.hypot(x - self.start_xy[0], y - self.start_xy[1])
        self.get_logger().info(
            f'ODOM path={self.path_len:.2f} m from_start={disp:.2f} m pos=({x:.2f},{y:.2f})'
        )

    def timer_callback(self) -> None:
        now_s = self._now_sec()
        max_speed = float(self.get_parameter('max_speed').value)
        max_omega = float(self.get_parameter('max_angular_speed').value)
        lookahead = float(self.get_parameter('lookahead_distance').value)
        accel_limit = float(self.get_parameter('accel_limit').value)
        max_delta_v = accel_limit * self.dt

        # base = participant-3 watchdog + RAW_CMD passthrough (steering from lane_follower)
        base = evaluate_watchdog_and_mode(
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
            zone_target_xy=None,
            mode_max_speed=None,
        )
        if self.mode == 'HOLD':
            self.current_v = 0.0
            self.current_omega = 0.0

            self._publish_cmd_vel(0.0, 0.0)
            self._log_odom(now_s)
            self._publish_debug_markers()
            return

        if base.reason in ('emergency_stop', 'stale_cmd_raw'):
            self.current_v = 0.0
            self.current_omega = 0.0
            self._publish_cmd_vel(0.0, 0.0)
            self._log_odom(now_s)
            self._publish_debug_markers()
            return

        enable = bool(self.get_parameter('accel_stop_enable').value)
        if enable and self.accel_phase != 'done':
            dist = float(self.get_parameter('accel_distance').value)
            vmax = float(self.get_parameter('accel_max_speed').value)
            brake_r = float(self.get_parameter('accel_brake_radius').value)
            stop_r = float(self.get_parameter('accel_stop_radius').value)
            rem = dist - self.path_len
            start_d = float(self.get_parameter('accel_start_distance').value)
            if self.path_len < start_d:
                tv, tw, ph = base.v, base.omega, 'creep'
            elif rem > brake_r:
                tv, tw, ph = vmax, base.omega, 'accel'
            elif rem > stop_r:
                tv, tw, ph = vmax * rem / brake_r, base.omega, 'brake'
            else:
                tv, tw, ph = 0.0, 0.0, 'hold'
            if ph != self.accel_phase:
                self.accel_phase = ph
                self.get_logger().info(f'ACCEL_STOP phase={ph} path={self.path_len:.2f}')
            if ph == 'hold':
                if self.accel_hold_start is None:
                    self.accel_hold_start = now_s
                elif now_s - self.accel_hold_start >= float(self.get_parameter('brake_hold_sec').value):
                    self.accel_phase = 'done'
                    self.status_pub.publish(String(data='BRAKE_COMPLETE'))
                    self.get_logger().info(
                        f'ACCEL_STOP complete at path={self.path_len:.2f}, resume lane following')
            else:
                self.accel_hold_start = None
            self.current_v = ramp_value(self.current_v, tv, max_delta_v)
            self.current_omega = tw
        else:
            self.current_v = ramp_value(self.current_v, base.v, max_delta_v)
            self.current_omega = base.omega

        self._publish_cmd_vel(self.current_v, self.current_omega)
        self._log_odom(now_s)
        self._publish_debug_markers()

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
        marker.text = f'{self.mode}/{self.accel_phase} v={self.current_v:.2f} w={self.current_omega:.2f}'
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
