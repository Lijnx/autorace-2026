import math
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import Mock

import pytest
import yaml

from robocar_hardware import bench
from robocar_hardware.guard import footprint_hit, profile_errors, rover_error, sensor_error, valid_limits


PARAMS = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/bench.yaml').read_text())


@pytest.mark.parametrize('actual', [None, 0, True, 84.5, 85, math.nan])
def test_wrong_boot(tmp_path, actual):
    with pytest.raises(RuntimeError, match='STAT_BOOTCNT'):
        bench.reserve_wheel_test(tmp_path, 84, actual)
    assert not list(tmp_path.iterdir())


def test_one_attempt_per_boot(tmp_path):
    with pytest.raises(FileNotFoundError):
        bench.reserve_wheel_test(tmp_path / 'missing', 84, 84)
    bench.reserve_wheel_test(tmp_path, 84, 84.0)
    with pytest.raises(RuntimeError, match='Повторный Arm'):
        bench.reserve_wheel_test(tmp_path, 84, 84)
    bench.reserve_wheel_test(tmp_path, 85, 85)


def test_failed_sync_blocks_start_and_keeps_attempt(monkeypatch, tmp_path):
    monkeypatch.setattr(bench.os, 'fsync', Mock(side_effect=OSError('disk error')))
    monkeypatch.setattr(bench.rclpy, 'spin_once', lambda *args, **kwargs: None)
    with pytest.raises(OSError, match='disk error'):
        bench.Bench.reserve_attempt(Mock(), tmp_path, 124, 124, lambda: None)
    with pytest.raises(RuntimeError, match='Повторный Arm'):
        bench.check_boot(tmp_path, 124, 124)


def test_check_floor_cli_no_prompt_or_drive(monkeypatch, tmp_path):
    node = Mock(domain=23)
    monkeypatch.setattr(bench, 'Bench', Mock(return_value=node))
    monkeypatch.setattr(bench.sys, 'argv', ['bench', 'check-floor', '--domain', '23', '--boot', '99'])
    monkeypatch.setattr(bench, 'open', lambda *args: (tmp_path/'lock').open('a'), raising=False)
    monkeypatch.setattr(bench, 'rclpy', Mock())
    assert bench.main() == 0
    node.wrc_test.assert_called_once_with('check-floor', 99)
    node.forward.assert_not_called()
    node.wheel_test.assert_not_called()


def test_profile():
    ref = PARAMS['profile']
    actual = dict(ref, DDS_DOMAIN_ID=23, CRUISE_SPEED=0.10000000149)
    assert not profile_errors(actual, ref, 23)
    assert profile_errors(actual, ref, 24)
    # Values read on 22 Dec. 4.7 can migrate ARMING_CHECK=0 to SKIPCHK=-1.
    actual.update(ARMING_SKIPCHK=-1, MOT_THR_MAX=100, MOT_PWM_FREQ=16, WENC_CPR=3200)
    assert len(profile_errors(actual, ref, 23)) == 4
    assert profile_errors({}, ref, 23)


@pytest.mark.parametrize('param,value', [('speed_m_s', 0.11), ('speed_m_s', -0.1),
                                         ('duration_s', 1.1), ('duration_s', math.nan),
                                         ('clearance_m', 0.25), ('scan_timeout_s', 5)])
def test_hard_limits(param, value):
    assert valid_limits(PARAMS)
    assert not valid_limits({**PARAMS, param: value})
    assert valid_limits({**PARAMS, param: value}, on_stand=True) == (param == 'clearance_m')


def test_rover():
    msg = dict(armed=True, flying=True, mode=15, failsafe=[], vehicle_type=1)
    assert not rover_error(Obj(**msg))
    for change in (dict(armed=False), dict(flying=False), dict(mode=4),
                   dict(failsafe=[22]), dict(vehicle_type=2)):
        assert rover_error(Obj(**{**msg, **change}))


def test_scan_and_odometry():
    def header(frame):
        return Obj(frame_id=frame, stamp=Obj(sec=10, nanosec=0))

    scan = Obj(header=header('laser_frame'), angle_min=-math.pi, angle_increment=math.pi/2,
               ranges=[2, 2, 0.1, 2], range_min=0.05, range_max=16)
    odom = Obj(header=header('odom'), child_frame_id='base_footprint',
               twist=Obj(twist=Obj(linear=Obj(x=0.0, y=0.0), angular=Obj(z=0.0))))
    now = 10_020_000_000
    assert not sensor_error(now, scan, odom, PARAMS)
    assert sensor_error(now, None, odom, PARAMS) == 'stale_scan'
    assert sensor_error(now, scan, None, PARAMS) == 'stale_odom'
    assert sensor_error(now + 400_000_000, scan, odom, PARAMS) == 'stale_scan'
    assert sensor_error(now - 100_000_000, scan, odom, PARAMS) == 'stale_scan'
    odom.header.stamp.sec -= 1
    assert sensor_error(now, scan, odom, PARAMS) == 'stale_odom'
    odom.header.stamp.sec += 1
    for value in (math.inf, math.nan):
        scan.ranges[0] = value
        assert sensor_error(now, scan, odom, PARAMS) == 'invalid_front_range'
    for value in (-math.inf, 0.20):
        scan.ranges[0] = value
        assert sensor_error(now, scan, odom, PARAMS) == 'obstacle'


def test_stand_obstacle_geometry():
    stamp = Obj(sec=10, nanosec=0)
    scan = Obj(header=Obj(frame_id='laser_frame', stamp=stamp), angle_min=-math.pi,
               angle_increment=math.pi/360, ranges=[2.0]*720, range_min=.05, range_max=16.)
    odom = Obj(header=Obj(frame_id='odom', stamp=stamp), child_frame_id='base_footprint',
               twist=Obj(twist=Obj(linear=Obj(x=0., y=0.), angular=Obj(z=0.))))

    def check(on_stand=True):
        return sensor_error(10_020_000_000, scan, odom, PARAMS, on_stand=on_stand)

    # C1 on the raised car: 52.45 cm, 40 degrees to the right, outside the body.
    scan.ranges[-80] = .5245
    assert check() == ''
    assert check(False) == 'obstacle'
    scan.ranges[-80] = 2.
    for angle, distance in [(0, .59), (15, .55), (0, .40), (0, .247)]:
        scan.ranges[angle*2] = distance
        assert check() == ''
        assert check(False) == 'obstacle'
        scan.ranges[angle*2] = 2.
    for angle, distance in [(0, .245), (40, .20), (-135, .17), (135, .17),
                             (90, .14), (0, -math.inf)]:
        scan.ranges[angle*2] = distance
        assert check() == 'obstacle'
        assert not sensor_error(10_020_000_000, scan, odom, PARAMS,
                                on_stand=True, wheels_free=True)
        scan.ranges[angle*2] = 2.
    scan.ranges = [math.inf]*720
    assert check() == 'invalid_front_range'
    scan.header.stamp = Obj(sec=9, nanosec=0)
    assert check() == 'stale_scan'
    assert sensor_error(10_020_000_000, scan, odom, PARAMS, on_stand=True,
                        wheels_free=True) == 'stale_scan'


def test_stand_reports_nearest_hit_from_lidar():
    # Rear right cable, measured on the stand: X=-50 mm, Y=-61 mm.
    x, y = -.050, -.061
    scan = Obj(angle_min=math.atan2(y, x)-math.pi, angle_increment=.01,
               ranges=[math.hypot(x, y), .13], range_min=.05, range_max=16.)
    assert footprint_hit(scan, math.pi) == pytest.approx((x, y))
    scan.ranges = [math.inf, .4]
    assert footprint_hit(scan, math.pi) is None
    scan.ranges[0] = -math.inf
    assert footprint_hit(scan, math.pi) == (0., 0.)


@pytest.mark.parametrize('fault', [None, 'obstacle', 'stale_scan', 'stale_odom', 'interrupt'])
def test_pulse_stops_once(monkeypatch, fault):
    # No ROS graph or hardware: exercise the exact command loop with a fake clock.
    clock = Obj(now=0.)
    monkeypatch.setattr(bench, 'time', Obj(monotonic=lambda: clock.now))

    def spin(node, timeout_sec):
        clock.now += timeout_sec
        if fault == 'interrupt':
            raise KeyboardInterrupt

    monkeypatch.setattr(bench.rclpy, 'spin_once', spin)
    node = Mock(cfg=PARAMS, wheels_free=False)
    node.enabled = bench.Bench.enabled.__get__(node)
    publisher = object()
    if fault:
        node.check_data.side_effect = RuntimeError(fault)
        with pytest.raises(KeyboardInterrupt if fault == 'interrupt' else RuntimeError):
            bench.Bench.pulse(node, publisher)
    else:
        bench.Bench.pulse(node, publisher)
    speeds = [call.args[1] for call in node.send.call_args_list]
    assert speeds == [0.1] * (1 if fault else 10) + [0.0]
    assert clock.now <= 1.0
    node.stop.assert_called_once_with()


def test_enable_failure_only_cancels():
    node = Mock(cfg=PARAMS)
    node.enabled = bench.Bench.enabled.__get__(node)
    node.request.side_effect = RuntimeError('not ready')
    with pytest.raises(RuntimeError, match='not ready'):
        bench.Bench.pulse(node, 'publisher')
    node.send.assert_called_once_with('publisher', 0.0)
    node.stop.assert_called_once_with()


def test_second_publisher_blocks_before_enable():
    node = Mock(cfg=PARAMS)
    node.get_parameter.return_value.value = False
    node.count_publishers.return_value = 1
    node.check_graph = bench.Bench.check_graph.__get__(node)
    node.check_inputs.side_effect = lambda: bench.Bench.check_inputs(node)
    with pytest.raises(RuntimeError, match='издатель'):
        bench.Bench.forward(node)
    node.request.assert_not_called()
    node.create_publisher.assert_not_called()
