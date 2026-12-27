from dataclasses import replace
import math
from pathlib import Path
from unittest.mock import Mock

import pytest
import yaml

from robocar_hardware import race
from robocar_hardware.odometry import Sample
from robocar_hardware.track import Track, valid_lap_velocity


CFG = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/bench.yaml').read_text())


def test_real_turn_and_abnormal_lap_velocities():
    # /odom, to_bumps, run-20261225-124207; forward command 0.15 m/s.
    row = Sample(0, 0, 0., 0., 0., .152175646, -.057286054, .109765030, .1)
    assert valid_lap_velocity(row)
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
def test_no_drive_without_explicit_confirmation(monkeypatch, tty, answer):
    monkeypatch.setattr(race, 'prepared_boot', lambda _: 116)
    monkeypatch.setattr(race.sys, 'stdin', Mock(isatty=lambda: tty))
    monkeypatch.setattr('builtins.input', lambda _: answer)
    bench = Mock()
    monkeypatch.setattr(race, 'Bench', bench)
    with pytest.raises(RuntimeError, match='Отменено'):
        race.race(23)
    bench.assert_not_called()


def test_ekf_drift_and_false_velocity():
    rows = [Sample(i*10**8, i*10**8, .00002*i, 0., 0., 0., 0., 0., .05)
            for i in range(51)]
    assert race.check_rest(rows, CFG)['count'] == 51
    with pytest.raises(RuntimeError, match='Недостаточно'):
        race.check_rest(rows[:-1], CFG)
    for change in (dict(x_m=.006), dict(vx_m_s=-24.52469), dict(yaw_rad=.02)):
        with pytest.raises(RuntimeError):
            race.check_rest(rows[:25]+[replace(rows[25], **change)]+rows[26:], CFG)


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
