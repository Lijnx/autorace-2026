"""Test the real runtime in isolation with synthetic AP, C1 and camera data."""
import math
import os
from pathlib import Path
import sys
from threading import Thread
import time

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ModeSwitch
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TwistStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as sensor
from rcl_interfaces.srv import GetParameters
from robocar_hardware.bench import Bench
from robocar_hardware.meter import TARGETS
from robocar_runtime.runtime import Runtime
from sensor_msgs.msg import Image, LaserScan


class Model(Node):
    """Use a simple integral of the AP commands for feedback, without physics."""
    def __init__(self, cfg, scenario):
        super().__init__('ap', start_parameter_services=False)
        self.profile = dict(cfg['profile'], DDS_DOMAIN_ID=self.context.get_domain_id())
        self.scenario = scenario
        self.mode = 15
        self.holds = 0
        self.commands = []
        self.speed = self.distance = 0.
        self.last = time.monotonic()
        self.clock_out = self.create_publisher(Time, '/ap/time', sensor)
        self.states = self.create_publisher(Status, '/ap/status', sensor)
        self.pose = self.create_publisher(PoseStamped, '/ap/pose/filtered', sensor)
        self.twist = self.create_publisher(TwistStamped, '/ap/twist/filtered', sensor)
        self.lidar = self.create_publisher(LaserScan, '/scan', sensor)
        self.image = self.create_publisher(Image, '/camera/image_raw', sensor)
        self.create_subscription(TwistStamped, '/ap/cmd_vel', self.command, sensor)
        self.frame = Image(width=640, height=480, encoding='bgr8', step=1920)
        self.frame.header.frame_id = 'camera_optical_frame'
        self.frame.data = bytes(self.frame.step * self.frame.height)
        self.scan = LaserScan(angle_min=-math.pi, angle_increment=math.pi/360,
                              range_min=0.05, range_max=12., ranges=[2.]*720)
        self.scan.header.frame_id = 'laser_frame'
        self.create_service(ModeSwitch, '/ap/mode_switch', self.hold)
        self.create_service(GetParameters, '/ap/get_parameters', self.params)
        self.create_timer(0.2, self.status)
        self.create_timer(0.1, self.sensors)
        self.create_timer(1/15, self.camera)

    def now(self):
        return self.get_clock().now().to_msg()

    def status(self):
        state = Status(vehicle_type=1, mode=self.mode, armed=True, flying=True)
        state.header.stamp = self.now()
        self.clock_out.publish(state.header.stamp)
        self.states.publish(state)

    def params(self, request, response):
        response.values = [Parameter(k, value=self.profile[k]).get_parameter_value()
                           for k in request.names]
        return response

    def hold(self, request, response):
        assert request.mode == 4
        self.holds += 1
        self.mode = response.curr_mode = 4
        response.status = True
        return response

    def command(self, msg):
        assert msg.twist.angular.z == 0 and 0 <= msg.twist.linear.x <= 0.10
        self.integrate()
        self.commands.append(msg.twist.linear.x)
        self.speed = msg.twist.linear.x

    def fault(self, name):
        return self.scenario == name and len(self.commands) >= 5

    def integrate(self):
        now = time.monotonic()
        self.distance += self.speed * (now-self.last)
        self.last = now

    def sensors(self):
        self.integrate()
        if not self.fault('stale_scan'):
            self.scan.header.stamp = self.now()
            if self.fault('obstacle') or self.fault('forward_clearance'):
                self.scan.ranges[0] = 0.4
            if self.fault('forward_obstacle'):
                self.scan.ranges[0] = 0.23
            if self.fault('forward_side') or self.fault('short_side'):
                self.scan.ranges[-80] = 0.5245
            self.lidar.publish(self.scan)
        if self.fault('stale_odom'):
            return
        p, t = PoseStamped(), TwistStamped()
        p.header.stamp = self.now()
        p.header.frame_id = 'base_link'
        t.header = p.header
        p.pose.position.x = 0. if self.scenario == 'no_progress' else self.distance
        p.pose.orientation.w = 1.
        t.twist.linear.x = 0. if self.scenario == 'no_progress' else self.speed
        if self.fault('abnormal_velocity'):
            t.twist.linear.y = -21.91  # previously observed on the stationary stand
        self.pose.publish(p)
        self.twist.publish(t)

    def camera(self):
        if not self.fault('stale_camera'):
            self.frame.header.stamp = self.now()
            self.image.publish(self.frame)


def main(scenario):
    if (not Path('/.dockerenv').exists() or os.listdir('/sys/class/net') != ['lo']
            or any(Path('/dev', d).exists() for d in ('ttyS3', 'ttyS0', 'video0'))):
        raise SystemExit('Only inside the isolated simulation container')
    rclpy.init(args=['--ros-args', '-p', 'ap_estimator_verified:=true'])
    bench = Bench(camera=True)
    runtime = Runtime()
    model = Model(bench.cfg, scenario)
    executor = SingleThreadedExecutor()
    executor.add_node(model)
    executor.add_node(runtime)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        if not bench.wait(6, lambda: all(k in bench.last for k in
                                         ('/odom', '/scan', '/camera/image_raw'))):
            raise RuntimeError(f'No sensor data: {list(bench.last)}')
        action, _, fault = scenario.partition('_')
        if action in ('meter', 'short', 'forward'):
            expected = ('obstacle' if action != 'forward' else None) if fault == 'side' else fault or None
            if scenario == 'forward_clearance':
                expected = None
        else:
            action, expected = 'meter', scenario
        try:
            bench.forward('test-' + action)
        except RuntimeError as exc:
            if str(exc) != expected:
                raise
        else:
            assert expected is None, 'fault did not stop the robot'
        bench.wait(0.5)
        print(f'{scenario}: commands={len(model.commands)}, holds={model.holds}, '
              f'final speed={model.speed:.5f} m/s')
        assert model.holds == 1 and model.mode == 4 and abs(model.speed) < 0.005
        assert model.commands[-1] == 0 and min(model.commands[:-1]) > 0
        if scenario == 'no_progress':
            assert 14 <= len(model.commands) <= 19
        elif action == 'forward' and not expected:
            assert 9 <= len(model.commands) <= 12
        elif expected:
            assert len(model.commands) <= 11
        else:
            assert abs(model.distance - TARGETS['test-' + scenario]) <= 0.03
    finally:
        for name, stamps in [('camera', bench.camera_times), ('lidar', bench.scan_times)]:
            if len(stamps) > 1:
                dt = (stamps[-1]-stamps[0])*1e-9
                gap = max(b-a for a, b in zip(stamps, stamps[1:]))*1e-9
                print(f'{name}: {(len(stamps)-1)/dt:.2f} Hz, max gap {gap:.3f} s')
        executor.shutdown()
        thread.join()
        for node in (bench, runtime, model):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main(sys.argv[1])
