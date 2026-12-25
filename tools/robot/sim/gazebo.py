"""Exercise the floor algorithm on native Gazebo timestamps, without an AP."""
import os
from pathlib import Path
import sys

from geometry_msgs.msg import TwistStamped
import rclpy
from robocar_hardware.bench import Bench
from robocar_hardware.guard import sensor_error
from robocar_hardware.meter import StraightRun, stationary


class Simulator(Bench):
    def __init__(self, scenario):
        super().__init__(camera=True)
        self.scenario = scenario
        self.started = None

    def observe(self, topic, msg):
        if self.started and self.now() - self.started >= 500_000_000:
            if topic == {'stale_scan': '/scan', 'stale_camera': '/camera/image_raw',
                         'stale_odom': '/odom'}.get(self.scenario):
                return
        super().observe(topic, msg)

    def test(self):
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('Gazebo requires /clock')
        run = StraightRun(self.cfg, 'test-short' if self.scenario == 'short' else 'test-meter')
        if not self.wait(45, lambda: self.now() > 0 and '/odom' in self.last
                         and len(self.scan_times) >= 5 and len(self.camera_times) >= 5):
            raise RuntimeError(f'Missing model sensors: {list(self.last)}')
        if self.count_publishers('/cmd_vel') or self.count_publishers('/ap/cmd_vel'):
            raise RuntimeError('Unexpected command publisher')
        pub = self.create_publisher(TwistStamped, '/cmd_vel', 1)
        if not self.wait(3, lambda: pub.get_subscription_count() == 1):
            raise RuntimeError('Missing adapter')
        self.started = next_send = self.now()
        previous = None
        reason = None
        try:
            while not run.finished:
                now = self.now()
                error = sensor_error(now, self.last['/scan'], self.last['/odom'], self.cfg)
                if error:
                    raise RuntimeError(error)
                self.floor_checks()
                odom = self.last['/odom']
                if previous is not odom:
                    run.update(self.row(odom))
                    previous = odom
                if (now - self.started)*1e-9 >= run.timeout:
                    raise RuntimeError('drive_timeout')
                if run.finished:
                    break
                if now >= next_send:
                    if self.count_publishers('/cmd_vel') != 1:
                        raise RuntimeError('Unexpected command publisher')
                    self.send(pub, run.command())
                    next_send = now + 100_000_000
                rclpy.spin_once(self, timeout_sec=0.02)
        except RuntimeError as exc:
            reason = str(exc)
        finally:
            self.send(pub, 0.)
        stopped = self.now()
        assert self.wait(15, lambda: self.now() - stopped >= 800_000_000)
        print(f'{self.scenario}: {run.result()}, {(stopped-self.started)*1e-9:.3f} s, '
              f'stop={reason or "target"}, frames={len(self.camera_times)}, scans={len(self.scan_times)}')
        assert reason == (None if self.scenario in ('meter', 'short') else self.scenario)
        if reason != 'stale_odom':
            assert stationary(self.row(self.last['/odom']))


if __name__ == '__main__':
    if (not Path('/.dockerenv').exists() or os.listdir('/sys/class/net') != ['lo']
            or any(Path('/dev', d).exists() for d in ('ttyS3', 'ttyS0', 'video0'))):
        raise SystemExit('Only inside the isolated simulation container')
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = Simulator(sys.argv[1])
    try:
        node.test()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
