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
from robocar_hardware.guard import camera_error, footprint_blocked, turn_clearance
from robocar_hardware.meter import RestCheck, StraightRun, Turn, legs
from robocar_hardware.odometry import Sample


CFG = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/bench.yaml').read_text())
ZERO = Sample(10**9, 10**9, 0., 0., 0., 0., 0., 0., 0.)


def step(i, **values):
    stamp = ZERO.stamp_ns + i * 100_000_000
    return replace(ZERO, stamp_ns=stamp, twist_ns=stamp, **values)


def test_rest_window_and_heading_wrap():
    check = RestCheck(CFG)
    for i in range(31):
        assert not check.ready()
        check.update(step(i, yaw_rad=(-1)**i * (math.pi-.001)))
    assert check.ready()
    with pytest.raises(RuntimeError, match='not_stationary'):
        check.update(step(31, vx_m_s=.025))


def test_boot_129_waiting_for_light():
    check = RestCheck(CFG)
    check.duration = 5.
    for i in range(51):
        check.update(step(i, yaw_rad=.000064*i))
    assert check.ready()
    check.waiting_light = True
    for i in range(51, 161):
        check.update(step(i, yaw_rad=.000064*i, wz_rad_s=-.001))
    assert check.ready()
    with pytest.raises(RuntimeError, match='not_stationary'):
        check.update(step(161, vx_m_s=.025))
    check.waiting_light = False
    check.update(step(161, yaw_rad=.0103))
    with pytest.raises(RuntimeError, match='stationary_odom_drift'):
        check.update(step(162, yaw_rad=.022))


def test_boot_130_hold_and_reconnect():
    check = RestCheck(CFG, resume_lap=True)
    for i in range(149):
        check.update(step(i, yaw_rad=.010002*i/148, x_m=.00188*i/148))
    assert check.ready()
    check.update(step(156, yaw_rad=.011))
    assert not check.ready()
    for i in range(157, 160):
        check.update(step(i, yaw_rad=.011))
    assert check.ready()
    with pytest.raises(RuntimeError, match='stationary_odom_drift'):
        check.update(step(160, yaw_rad=.011, x_m=.01))


def test_stand_requires_ten_seconds_of_stillness():
    from robocar_hardware.stand import stable
    rows = [step(i, yaw_rad=.000064*i) for i in range(101)]
    assert stable(rows, 10.)
    assert not stable(rows[1:], 10.)
    rows[36] = step(36, vx_m_s=.04)
    assert not stable(rows, 10.)


@pytest.mark.parametrize('action,sign', [('test-left', 1), ('test-right', -1)])
def test_pivot_and_coast_across_pi(action, sign):
    run, = legs(CFG, action)
    assert run.command() == 0.
    for i in range(53):
        run.update(step(i, yaw_rad=math.remainder(sign*(3.1+i*.03), 2*math.pi),
                        wz_rad_s=sign*.30 if i else 0.))
        assert run.command() == (sign*.30 if i < 51 else 0.)
    run.update(step(53, yaw_rad=math.remainder(sign*(3.1+math.pi/2), 2*math.pi)))
    run.check_target()
    assert run.yaw == pytest.approx(sign*math.pi/2)
    assert run.finished and run.command() == 0.


@pytest.mark.parametrize('bad,reason', [
    (step(1, vx_m_s=.08), 'abnormal_velocity'),
    (step(1, wz_rad_s=.61), 'abnormal_velocity'),
    (step(1, yaw_rad=-.06), 'wrong_turn'),
    (step(1, yaw_rad=.08), 'odom_jump'),
    (step(1, x_m=.071), 'turn_drift'),
    (step(4), 'odom_time_gap'),
])
def test_turn_faults(bad, reason):
    run = Turn(CFG, 1)
    run.update(ZERO)
    with pytest.raises(RuntimeError, match=reason):
        run.update(bad)


def test_turn_gyro_mismatch():
    run = Turn(CFG, -1)
    run.update(ZERO)
    with pytest.raises(RuntimeError, match='inconsistent_yaw'):
        for i in range(1, 7):
            run.update(step(i, yaw_rad=-i*.03))


def test_sweep_behind_robot():
    scan = LaserScan(angle_min=-math.pi, angle_increment=math.pi/360,
                     ranges=[2.]*720, range_min=.05, range_max=12.)
    assert turn_clearance(scan, CFG) == ''
    scan.ranges[360] = .15
    assert not footprint_blocked(scan, math.pi)
    assert turn_clearance(scan, CFG) == 'turn_obstacle'
    scan.ranges = [math.inf]*719+[1.]
    assert turn_clearance(scan, CFG) == 'turn_scan_incomplete'


def test_segments_are_independent():
    first, second = legs(CFG, 'test-resume')
    assert first.target == second.target == .5
    first.update(ZERO)
    assert first.command() == .1 and second.command() == 0.
    a, b, c = legs(CFG, 'test-corner')
    assert a.target == c.target == .30 and b.direction == 1


@pytest.mark.parametrize('bad,reason', [
    (step(1, x_m=.006), 'stationary_odom_drift'),
    (step(1, yaw_rad=.012), 'stationary_odom_drift'),
    (step(3), 'odom_time_gap'), (step(0), 'odom_time_gap'),
    (step(1, vy_m_s=-21.91), 'not_stationary'),
    # First stationary DDS pair of 20261226T050653Z-ivrjRn, COMPASS_USE=0.
    (Sample(3135652119000, 3135652369000, -507.87384, 1639.20801, -1.33418,
            -24.52469, -.00756, -.00031, -.00326), 'not_stationary'),
])
def test_bad_rest_sample(bad, reason):
    check = RestCheck(CFG)
    check.update(ZERO)
    with pytest.raises(RuntimeError, match=reason):
        check.update(bad)
    assert not check.ready()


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


@pytest.mark.parametrize('action', ['test-short', 'test-meter'])
def test_boot_105_speed_peak(action):
    # /odom samples around the first meter attempt's stop, including coast.
    run = StraightRun(CFG, action)
    for ns, x, y, yaw, vx, vy, wz in [
        (1798268085174844052, -.0006072, -.0000749, .0032503, -.001023, -.0005741, .0006332),
        (1798268085276785052, .0010687, -.0001607, -.0018485, .0442167, .0033698, -.0551844),
        (1798268085381778052, .0087504, -.0000984, .0001041, .0744603, .0051704, .0119846),
        (1798268085482768052, .0175869, -.0000394, .0034089, .0972098, -.0013478, .0360032),
        (1798268085583801052, .0278551, .0000885, -.0040408, .1060172, -.0009817, -.0651354),
        (1798268085684784052, .0386528, .0000904, -.0067662, .1063172, .0004259, -.0346054),
        (1798268085786786052, .0497949, .0001072, -.0073022, .1144196, -.0013126, -.0042088),
        (1798268085888984052, .0617100, .0000192, -.0040089, .1218848, .0062881, .0281805),
        (1798268085989974052, .0739802, .0001491, -.0076184, .1299818, -.0048262, -.0241961),
        (1798268086090791052, .0858542, .0000509, -.0091208, .1092585, .0069197, -.0239775),
    ]:
        run.update(Sample(ns, ns, x, y, yaw, vx, vy, wz, 0.))
    assert run.peak_speed == pytest.approx(.1299818)
    assert run.command() == (.10 if action == 'test-meter' else .05)


def test_speed_limit_independent_of_position_jump():
    run = StraightRun(CFG, 'test-meter')
    run.update(ZERO)
    run.update(step(1, vx_m_s=.15, x_m=.009))
    assert run.command() == .10
    with pytest.raises(RuntimeError, match='abnormal_velocity'):
        run.update(step(2, vx_m_s=.15, vy_m_s=.01, x_m=.024))
    run = StraightRun(CFG, 'test-meter')
    run.update(ZERO)
    with pytest.raises(RuntimeError, match='odom_jump'):
        run.update(step(1, vx_m_s=.10, x_m=.018))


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


@pytest.mark.parametrize('action', ['test-short', 'test-meter'])
def test_delayed_start(action):
    run = StraightRun(CFG, action)
    for i in range(19):
        run.update(step(i))
        assert run.command() == .10
    run.update(step(19, x_m=.003, vx_m_s=.06))
    run.update(step(20, x_m=.011, vx_m_s=.10))
    assert run.forward == pytest.approx(.011)


def test_rollback_from_peak_at_low_speed():
    run = StraightRun(CFG, 'test-short')
    run.update(ZERO)
    run.update(step(1, x_m=.009, vx_m_s=.09))
    run.update(step(2, x_m=.017, vx_m_s=.07))
    with pytest.raises(RuntimeError, match='reverse_motion'):
        for i in range(3, 10):
            run.update(step(i, x_m=.017-.0018*(i-2), vx_m_s=-.018))


@pytest.mark.parametrize('fault', ['off_course', 'inconsistent_odom'])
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
    node = Mock(cfg=CFG, rest=None)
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
