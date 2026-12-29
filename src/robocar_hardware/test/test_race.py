from dataclasses import replace
import math
from pathlib import Path
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from robocar_hardware import race
from robocar_hardware.recording import recording
from robocar_hardware.odometry import Sample, ekf_failure
from robocar_hardware.track import Track, valid_lap_velocity


CFG = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/bench.yaml').read_text())


def test_recording_unavailable_does_not_swallow_controller_fault(tmp_path):
    with pytest.raises(RuntimeError, match='emergency_stop'):
        with recording(23, 121, 'race', tmp_path/'missing') as path:
            assert path is None
            raise RuntimeError('emergency_stop')


def test_diagnostic_requires_prepared_boot_before_capture(monkeypatch):
    recorder = Mock()
    monkeypatch.setattr(race, 'recording', recorder)
    monkeypatch.setattr(race, 'prepared_boot', Mock(side_effect=RuntimeError('not prepared')))
    with pytest.raises(RuntimeError, match='not prepared'):
        race.diagnose(23)
    recorder.assert_not_called()


def test_c1_boot_121_short_group_and_nearby_return():
    # 28 Dec, c1-JUpnKqO9.npz, scan 1. Adjacent bins outside the excerpt are empty.
    scan = SimpleNamespace(ranges=np.full(720, math.inf), angle_min=-math.pi,
                           angle_increment=math.tau/719, range_min=.05, range_max=16.)
    scan.ranges[237:239] = .0125
    scan.ranges[242:246] = [7.5865, 7.5865, 7.6025, 7.6025]
    bench = SimpleNamespace(cfg=CFG, last={'/scan': scan})
    track = Track()
    track.filter_c1_outliers = False
    assert not track.clear(bench)
    track.filter_c1_outliers = True
    assert track.clear(bench)
    scan.ranges[239] = .14
    assert track.points(bench).shape == (1, 2)
    assert not track.clear(bench)


def test_real_turn_and_abnormal_lap_velocities():
    # /odom, to_bumps, run-20261225-124207; forward command 0.15 m/s.
    row = Sample(0, 0, 0., 0., 0., .152175646, -.057286054, .109765030, .1)
    assert valid_lap_velocity(row)
    assert valid_lap_velocity(replace(row, vx_m_s=-.09), reverse=True)
    assert not valid_lap_velocity(replace(row, vx_m_s=-.16), reverse=True)
    for vx in (-.0342, -.0436, -.0443):
        assert not valid_lap_velocity(replace(row, vx_m_s=vx))
        assert valid_lap_velocity(replace(row, vx_m_s=vx), pivot=True)
    assert not valid_lap_velocity(replace(row, vx_m_s=-.071), pivot=True)
    for change in (dict(vx_m_s=-.021), dict(wz_rad_s=1.201), dict(vy_m_s=math.nan),
                   dict(vx_m_s=.449), dict(vy_m_s=-21.91)):
        assert not valid_lap_velocity(replace(row, **change))


@pytest.mark.parametrize('bad', [None, True, 0, -1, 115.5, math.nan, math.inf, '116'])
def test_invalid_dds_boot(tmp_path, bad):
    with pytest.raises(RuntimeError, match='STAT_BOOTCNT'):
        race.checked_boot(bad, directory=tmp_path)


def test_ready_requires_preparation_same_boot_domain_and_unused_attempt(tmp_path):
    path = tmp_path / 'ready'
    with pytest.raises(RuntimeError, match='prepare-race'):
        race.prepared_boot(23, path, tmp_path)
    path.write_text('23 116\n')
    assert race.prepared_boot(23, path, tmp_path) == 116
    with pytest.raises(RuntimeError, match='Домен'):
        race.prepared_boot(24, path, tmp_path)
    assert race.checked_boot(116., 116, tmp_path) == 116
    with pytest.raises(RuntimeError, match='STAT_BOOTCNT'):
        race.checked_boot(117., 116, tmp_path)
    (tmp_path/'boot-116.once').touch()
    with pytest.raises(RuntimeError, match='Повторный Arm'):
        race.prepared_boot(23, path, tmp_path)


@pytest.mark.parametrize('tty,answer', [(False, 'TRACK'), (True, ''), (True, 'START')])
@pytest.mark.parametrize('flags', [{}, dict(no_light=True, no_gate=True)])
def test_no_drive_without_explicit_confirmation(monkeypatch, tty, answer, flags):
    monkeypatch.setattr('robocar_hardware.stand.align', Mock())
    monkeypatch.setattr(race, 'prepared_boot', lambda _: 116)
    monkeypatch.setattr(race.sys, 'stdin', Mock(isatty=lambda: tty))
    monkeypatch.setattr('builtins.input', lambda _: answer)
    bench = Mock()
    monkeypatch.setattr(race, 'Bench', bench)
    with pytest.raises(RuntimeError, match='Отменено'):
        race.race(23, **flags)
    bench.assert_not_called()


def test_normal_track_confirmation_cannot_enable_parking(monkeypatch):
    monkeypatch.setattr('robocar_hardware.stand.align', Mock())
    monkeypatch.setattr(race, 'prepared_boot', lambda _: 116)
    monkeypatch.setattr(race.sys, 'stdin', Mock(isatty=lambda: True))
    monkeypatch.setattr('builtins.input', lambda _: 'TRACK')
    with pytest.raises(RuntimeError, match='Отменено'):
        race.race(23, parking=True)


def test_parked_supervisor_checks_sweep_before_guided():
    track = Track()
    track.scan_config.update(parking=True, parking_speed=.09)
    scan = SimpleNamespace(ranges=np.full(720, math.inf), angle_min=-math.pi,
                           angle_increment=math.pi/360, range_min=.05, range_max=12.)
    bench = SimpleNamespace(cfg=CFG, last={'/scan': scan})
    track.observe(1., 'park_hold', True, 0., 0.)
    assert track.clear(bench)
    scan.ranges[300:420] = math.nan
    assert not track.clear(bench)
    scan.ranges[:] = math.inf
    scan.ranges[360] = .14  # 270 mm behind axle: clear at rest, inside reverse sweep.
    assert not track.clear(bench)
    track.observe(2., 'gate_wait', True, 0., 0.)
    assert track.clear(bench)


def test_ekf_drift_and_false_velocity():
    rows = [Sample(i*10**8, i*10**8, .00002*i, 0., 0., 0., 0., 0., .05)
            for i in range(51)]
    assert race.check_rest(rows, CFG)['count'] == 51
    with pytest.raises(RuntimeError, match='Недостаточно'):
        race.check_rest(rows[:-1], CFG)
    for change in (dict(x_m=.006), dict(vx_m_s=-24.52469), dict(yaw_rad=.02)):
        with pytest.raises(RuntimeError):
            race.check_rest(rows[:25]+[replace(rows[25], **change)]+rows[26:], CFG)


def test_boot_129_missing_odom_after_ekf_divergence():
    # First three AP poses, last paired AP speed, 20261228T050432Z-race-129-pwl8heic.
    poses = [(1065373075000, -700.203674, -2403.173828),
             (1065474180000, -700.602661, -2405.332520),
             (1065576153000, -701.000916, -2407.491211)]
    twist = Mock()
    twist.header.stamp = SimpleNamespace(sec=1065, nanosec=576217000)
    twist.twist.linear = SimpleNamespace(x=-3.7793858, y=-21.552053)
    node = Mock(cfg=CFG, last={'/ap/twist/filtered': twist}, ap_poses=poses,
                wait_perception=True, rest_error=None,
                received=dict.fromkeys(('/ap/pose/filtered', '/ap/twist/filtered'), time.monotonic()))
    node.estimator_failure = race.Bench.estimator_failure.__get__(node)
    with pytest.raises(RuntimeError, match='ekf_diverged: Pixhawk сообщает 21.88'):
        race.Bench.floor_sensors(node)
    assert not ekf_failure(poses, .002)
    assert not ekf_failure(poses[:2], 21.88)
    assert not ekf_failure([*poses[:2], (poses[2][0], *poses[1][1:])], 21.88)
    node.received['/ap/pose/filtered'] -= 1.
    with pytest.raises(RuntimeError, match='stale_odom'):
        race.Bench.floor_sensors(node)


def test_sensor_timestamps():
    assert race.sensor_rate('C1', [-10**9, 0, 100000000, 200000000], 0) == 10
    for stamps in ([], [1, 2], [1, 1, 3], [3, 2, 1], [1, 2, 500000000]):
        with pytest.raises(RuntimeError):
            race.sensor_rate('C1', stamps, 0)


def test_wait_recovers_before_arm(monkeypatch):
    track = Track()
    bench = Mock(camera_times=[1, 2, 3], scan_times=[1, 2, 3])
    track.clear = Mock(return_value=True)
    faults = ['camera_covered', 'stale_camera', 'stale_detector', 'invalid_scan', 'stale_scan']
    track.decision = Mock(side_effect=[(1., state, False, 0., 0.) for state in faults]
                          + [(2., 'wait_green', True, 0., 0.)])
    monkeypatch.setattr(race.rclpy, 'spin_once', Mock())
    check = Mock(return_value='')
    track.wait_green(bench, check)
    assert track.start == 2. and check.call_count == len(faults)+1


@pytest.mark.parametrize('state', ['stale_odom', 'emergency_stop', 'detector_conflict', 'future_scan'])
def test_no_retry_of_hard_faults(state):
    track = Track()
    track.decision = Mock(return_value=(1., state, False, 0., 0.))
    with pytest.raises(RuntimeError, match=state):
        track.wait_green(Mock(), lambda: '')
