
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, String


class MissionManager(Node):
    """Coordinates race stages and keeps Motion Control in a safe mode."""

    def __init__(self):
        super().__init__('mission_manager')

        self.declare_parameter('control_rate_hz', 5.0)
        self.declare_parameter('traffic_timeout', 120.0)
        self.declare_parameter(
            'test_start_without_traffic_light',
            False,
        )
        self.declare_parameter('start_timeout', 45.0)
        self.declare_parameter('track_timeout', 240.0)
        self.declare_parameter('barrier_timeout', 120.0)
        self.declare_parameter('finish_timeout', 240.0)
        self.declare_parameter('camera_fault_grace', 3.0)

        self.start_timeout = float(self.get_parameter('start_timeout').value)
        self.traffic_timeout = float(
            self.get_parameter('traffic_timeout').value
        )
        self.test_start_without_traffic_light = bool(
            self.get_parameter(
                'test_start_without_traffic_light'
            ).value
        )
        self.track_timeout = float(self.get_parameter('track_timeout').value)
        self.barrier_timeout = float(self.get_parameter('barrier_timeout').value)
        self.finish_timeout = float(self.get_parameter('finish_timeout').value)
        self.camera_fault_grace = float(
            self.get_parameter('camera_fault_grace').value
        )

        self.state = 'WAIT_GREEN'
        self.green_confirmed = False
        self.state_entered = time.monotonic()

        self.barrier_state = None
        self.stop_line_state = None
        self.finish_state = None
        self.motion_state = None

        self.mode_pub = self.create_publisher(
            String, '/state_machine/mode', 10
        )
        self.status_pub = self.create_publisher(
            String, '/mission/manager/status', 10
        )
        self.stop_line_enable_pub = self.create_publisher(
            Bool, '/mission/stop_line/enable', 10
        )
        self.finish_enable_pub = self.create_publisher(
            Bool, '/mission/finish/enable', 10
        )

        transient_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(
            String,
            '/mission/barrier/status',
            self._barrier_callback,
            transient_qos,
        )
        self.create_subscription(
            String,
            '/mission/stop_line/status',
            self._stop_line_callback,
            transient_qos,
        )
        self.create_subscription(
            String,
            '/mission/finish/status',
            self._finish_callback,
            transient_qos,
        )
        self.create_subscription(
            String,
            '/motion_control/status',
            self._motion_callback,
            transient_qos,
        )
        self.create_subscription(
            String,
            '/mission/traffic_light/status',
            self._traffic_light_callback,
            transient_qos,
        )

        rate = max(1.0, float(self.get_parameter('control_rate_hz').value))
        self.timer = self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f'Mission Manager started: {self.state}'
        )

    def _barrier_callback(self, msg):
        self.barrier_state = msg.data.strip().upper()

    def _stop_line_callback(self, msg):
        self.stop_line_state = msg.data.strip().upper()

    def _finish_callback(self, msg):
        self.finish_state = msg.data.strip().upper()

    def _motion_callback(self, msg):
        self.motion_state = msg.data.strip().upper()

    def _traffic_light_callback(self, msg):
        traffic_state = msg.data.strip().upper()

        if traffic_state == 'GREEN_CONFIRMED':
            if not self.green_confirmed:
                self.get_logger().info(
                    'Green traffic light confirmed. '
                    'Start sequence authorized.'
                )

            self.green_confirmed = True

    def _set_state(self, state):
        if state == self.state:
            return

        self.get_logger().info(
            f'Mission state: {self.state} -> {state}'
        )
        self.state = state
        self.state_entered = time.monotonic()

    def _fault(self, reason):
        self.get_logger().error(f'Mission FAULT: {reason}')
        self._set_state('FAULT')

    def _publish_outputs(self):
        mode = 'HOLD'
        stop_line_enabled = False
        finish_enabled = False

        if self.state in (
            'START_SEQUENCE',
            'FOLLOW_TRACK',
            'FOLLOW_TO_FINISH',
        ):
            mode = 'RAW_CMD'

        if self.state in ('FOLLOW_TRACK', 'WAIT_BARRIER'):
            stop_line_enabled = True

        if self.state in ('FOLLOW_TO_FINISH', 'FINISHED'):
            finish_enabled = True

        self.mode_pub.publish(String(data=mode))
        self.stop_line_enable_pub.publish(
            Bool(data=stop_line_enabled)
        )
        self.finish_enable_pub.publish(
            Bool(data=finish_enabled)
        )
        self.status_pub.publish(String(data=self.state))

    def _tick(self):
        elapsed = time.monotonic() - self.state_entered

        if self.state == 'WAIT_GREEN':
            if (
                self.green_confirmed
                or self.test_start_without_traffic_light
            ):
                self._set_state('START_SEQUENCE')

            elif elapsed > self.traffic_timeout:
                self._fault(
                    'Green traffic light was not confirmed in time'
                )

        elif self.state == 'START_SEQUENCE':
            if self.motion_state == 'BRAKE_COMPLETE':
                self._set_state('FOLLOW_TRACK')
            elif elapsed > self.start_timeout:
                self._fault(
                    'Initial acceleration/braking sequence timed out'
                )

        elif self.state == 'FOLLOW_TRACK':
            if self.stop_line_state == 'STOP':
                self._set_state('WAIT_BARRIER')
            elif (
                self.stop_line_state == 'CAMERA_UNAVAILABLE'
                and elapsed > self.camera_fault_grace
            ):
                self._fault('Stop-line camera unavailable')

        elif self.state == 'WAIT_BARRIER':
            if self.barrier_state == 'OPEN':
                self._set_state('FOLLOW_TO_FINISH')
            elif (
                self.barrier_state == 'CAMERA_UNAVAILABLE'
                and elapsed > self.camera_fault_grace
            ):
                self._fault('Barrier camera unavailable')
            elif elapsed > self.barrier_timeout:
                self._fault('Barrier did not open in time')

        elif self.state == 'FOLLOW_TO_FINISH':
            if self.finish_state == 'DONE':
                self._set_state('FINISHED')
            elif elapsed > self.finish_timeout:
                self._fault('Finish line was not reached in time')

        self._publish_outputs()


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()