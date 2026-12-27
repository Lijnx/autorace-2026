"""Final watchdog for stamped commands. Only the mission may request motion."""
import math
import signal
from threading import Event
from typing import Optional

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String


class CommandGuard:
    """Keep the original timestamp. Never turn a stop into a ramp or a restart."""

    def __init__(self, timeout: float, skew: float, max_speed: float = .10,
                 *, parking: bool = False) -> None:
        if not 0 < timeout <= .25 or not 0 <= skew <= .05 or not 0 < max_speed <= .30:
            raise ValueError('Invalid command timeout or clock skew')
        self.timeout, self.skew = timeout, skew
        self.max_speed = max_speed
        self.min_speed = -.10 if parking else 0.
        self.stamp: Optional[float] = None
        self.fault: Optional[str] = None
        self.started = False
        self.v = self.w = 0.

    def update(self, stamp: float, v: float, w: float, now: float) -> None:
        if not all(map(math.isfinite, (stamp, v, w, now))):
            self.fault = 'nonfinite_command'
        elif not self.min_speed <= v <= self.max_speed + 1e-6 or abs(w) > .300001:
            self.fault = 'command_limit'
        elif not -self.skew <= now - stamp <= self.timeout:
            # The first idle seconds can straddle /clock discovery on a warm
            # world. Never discard a nonzero request or any sample after one.
            if not self.started and self.v == self.w == v == w == 0. and stamp > 0.:
                return
            self.fault = 'invalid_stamp'
        elif self.stamp is not None and stamp < self.stamp:
            self.fault = 'clock_reversed'
        elif self.started and self.stamp is not None and stamp - self.stamp > self.timeout:
            self.fault = 'command_gap'
        self.stamp, self.v, self.w = stamp, v, w

    def output(self, now: float) -> tuple[float, float, str]:
        if self.stamp is None or not -self.skew <= now - self.stamp <= self.timeout:
            if self.started:
                self.fault = self.fault or 'stale_cmd_raw'
            return 0., 0., self.fault or 'WAITING'
        if self.fault:
            return 0., 0., self.fault
        if self.v == self.w == 0:
            return 0., 0., 'HOLD'
        self.started = True
        return self.v, self.w, 'RAW_CMD'


class MotionControlNode(Node):
    """Own /cmd_vel only in an explicitly enabled simulation."""

    def __init__(self) -> None:
        super().__init__('motion_control_node')
        sim = self.get_parameter('use_sim_time').value
        drive = self.declare_parameter('drive', False).value
        if drive and not sim:
            raise ValueError('Physical motion requires the hardware supervisor')
        self.guard = CommandGuard(self.declare_parameter('timeout_s', .25).value,
                                  .025 if sim else 0., .30,
                                  parking=self.declare_parameter('parking', False).value)
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 1) if drive else None
        status = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/motion_control/status', status)
        self.previous = ''
        self.create_subscription(TwistStamped, '/state_machine/cmd_vel_raw', self.receive, 1)
        self.create_subscription(Bool, '/safety/emergency_stop', self.emergency, 1)
        self.create_timer(.025, self.tick)

    def receive(self, msg: TwistStamped) -> None:
        stamp = msg.header.stamp
        if msg.header.frame_id != 'base_link':
            self.guard.fault = 'invalid_frame'
        if any((msg.twist.linear.y, msg.twist.linear.z, msg.twist.angular.x, msg.twist.angular.y)):
            self.guard.fault = 'unsupported_axis'
        self.guard.update(stamp.sec + stamp.nanosec * 1e-9, msg.twist.linear.x,
                          msg.twist.angular.z, self.get_clock().now().nanoseconds * 1e-9)
        if self.guard.fault or (not msg.twist.linear.x and not msg.twist.angular.z):
            self.tick()

    def emergency(self, msg: Bool) -> None:
        if msg.data:
            self.guard.fault = 'emergency_stop'
            self.tick()

    def tick(self) -> None:
        if self.cmd and (self.count_publishers('/cmd_vel') != 1
                         or self.count_publishers('/state_machine/cmd_vel_raw') > 1):
            self.guard.fault = 'publisher_conflict'
        v, w, state = self.guard.output(self.get_clock().now().nanoseconds * 1e-9)
        if self.cmd:
            msg = TwistStamped()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
            self.cmd.publish(msg)
        if self.previous != state:
            self.status.publish(String(data=state))
            self.get_logger().info(state)
            self.previous = state


def main() -> None:
    """Run until shutdown or interruption."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MotionControlNode()
    stopping = Event()
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    try:
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        while rclpy.ok() and not stopping.is_set():
            executor.spin_once(timeout_sec=.05)
    finally:
        if rclpy.ok():
            node.guard.fault = 'shutdown'
            node.tick()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
