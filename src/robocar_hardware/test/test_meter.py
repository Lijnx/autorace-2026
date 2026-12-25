from dataclasses import replace
import math
from pathlib import Path
from unittest.mock import Mock

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import pytest
from sensor_msgs.msg import Image, LaserScan
import yaml

from robocar_hardware import bench
from robocar_hardware.guard import camera_error, footprint_blocked
from robocar_hardware.meter import StraightRun
from robocar_hardware.odometry import Sample


CFG = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/bench.yaml').read_text())
ZERO = Sample(10**9, 10**9, 0., 0., 0., 0., 0., 0., 0.)


def step(i, **values):
    stamp = ZERO.stamp_ns + i * 100_000_000
    return replace(ZERO, stamp_ns=stamp, twist_ns=stamp, **values)


@pytest.mark.parametrize('action,target', [('test-short', 0.15), ('test-meter', 1.)])
def test_straight_from_arbitrary_heading(action, target):
    run = StraightRun(CFG, action)
    assert run.command() == 0
    for i in range(round(100*target) + 1):
        run.update(step(i, x_m=1., y_m=-0.1+i/100, yaw_rad=math.pi/2, vx_m_s=0.1 if i else 0.))
        if i == 0:
            assert run.command() == 0.1
        if i == round(100*target) - 2:
            assert run.command() == 0.05
    assert run.forward == pytest.approx(target)
    assert abs(run.left) < 1e-6
    assert run.finished and run.command() == 0
    run.update(step(i+1, x_m=1., y_m=-0.1+target-0.002, yaw_rad=math.pi/2))
    assert run.command() == 0


def test_cross_pi():
    run = StraightRun(CFG, 'test-meter')
    run.update(replace(ZERO, yaw_rad=math.pi-0.01))
    run.update(step(1, yaw_rad=-math.pi+0.01))
    assert run.yaw == pytest.approx(0.02)


@pytest.mark.parametrize('bad,reason', [
    (ZERO, 'odom_time_gap'), (step(5), 'odom_time_gap'), (step(1, x_m=0.4), 'odom_jump'),
    (step(1, vx_m_s=-0.05), 'reverse_motion'), (step(1, wz_rad_s=0.31), 'abnormal_velocity'),
    (step(1, vx_m_s=0.16), 'abnormal_velocity'), (step(1, vy_m_s=0.05), 'abnormal_velocity'),
])
def test_invalid_motion(bad, reason):
    run = StraightRun(CFG, 'test-meter')
    run.update(ZERO)
    with pytest.raises(RuntimeError, match=reason):
        run.update(bad)


@pytest.mark.parametrize('fault', ['no_progress', 'off_course', 'inconsistent_odom'])
def test_slow_failures(fault):
    run = StraightRun(CFG, 'test-meter')
    with pytest.raises(RuntimeError, match=fault):
        for i in range(20):
            run.update(step(i, y_m=i*0.004 if fault == 'off_course' else 0.,
                            x_m=i*0.01 if fault == 'inconsistent_odom' else 0.))


def test_never_start_with_false_sideways_velocity():
    # Stationary EKF failure on 24 Dec, before the relative-heading experiment.
    run = StraightRun(CFG, 'test-meter')
    with pytest.raises(RuntimeError, match='not_stationary'):
        run.update(replace(ZERO, vy_m_s=-21.91))
    assert run.command() == 0


def test_camera_requires_recent_complete_frame_without_intrinsics():
    msg = Image(height=480, width=640, step=1920, encoding='bgr8')
    msg.header.frame_id = 'camera_optical_frame'
    msg.header.stamp.sec = 1
    assert camera_error(10**9, msg, CFG) == 'invalid_camera'
    msg.data = bytes(msg.height * msg.step)
    assert not camera_error(10**9, msg, CFG)
    assert camera_error(10**9-1, msg, CFG) == 'stale_camera'
    assert camera_error(1_310_000_000, msg, CFG) == 'stale_camera'


def test_rear_corner():
    scan = LaserScan(angle_min=math.pi/4, angle_increment=0.01,
                     ranges=[0.5], range_min=0.05, range_max=12.)
    assert not footprint_blocked(scan, math.pi)
    scan.ranges[0] = 0.16
    assert footprint_blocked(scan, math.pi)


def test_drive_feedback():
    node = Mock(cfg=CFG, received={}, last={})
    check = bench.Bench.check_feedback.__get__(node)
    check(1., 1.1)
    with pytest.raises(RuntimeError, match='missing_drive_feedback'):
        check(1., 1.4)
    msg = TwistStamped()
    node.received['/ap/cmd_vel'] = 1.8
    node.last['/ap/cmd_vel'] = msg
    with pytest.raises(RuntimeError, match='unexpected_drive_feedback'):
        check(1., 1.9)
    msg.twist.linear.x = 0.05
    check(1., 1.9)
    with pytest.raises(RuntimeError, match='missing_drive_feedback'):
        check(1., 2.2)


@pytest.mark.parametrize('issue', ['stale_camera', 'obstacle', 'interrupt', 'drive_timeout'])
def test_floor_always_cancels(monkeypatch, issue):
    node = Mock(cfg=CFG)
    node.enabled = bench.Bench.enabled.__get__(node)
    node.last = {'/odom': Odometry()}
    node.row.return_value = ZERO
    run = StraightRun(CFG, 'test-meter')
    error = KeyboardInterrupt if issue == 'interrupt' else RuntimeError
    if issue == 'drive_timeout':
        monkeypatch.setattr(bench, 'time', Mock(monotonic=Mock(side_effect=[0, 0, 0, 16])))
        monkeypatch.setattr(bench.rclpy, 'spin_once', Mock())
    else:
        monkeypatch.setattr(bench.rclpy, 'spin_once', Mock(side_effect=error(issue)))
    with pytest.raises(error, match=issue):
        bench.Bench.drive_distance(node, 'publisher', run)
    assert [c.args[1] for c in node.send.call_args_list] == [0.1, 0.]
    node.stop.assert_called_once_with()
