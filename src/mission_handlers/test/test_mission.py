"""Exercise the mission without a ROS clock, GPU or simulated referee."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from mission_handlers.mission.mission_manager import MissionManager
from mission_handlers.stop_line.stop_line_handler import line_distance


@pytest.fixture
def race():
    root = Path(__file__).resolve().parents[2] / 'robocar_lane' / 'config'
    params = {}
    for name in ('lane', 'race'):
        params.update(yaml.safe_load((root / (name+'.yaml')).read_text())
                      ['lane_follower']['ros__parameters'])
    m = MissionManager(params)
    m.odom(.9, (0., 0., 0.), 0., 0.)
    m.odom(1.1, (0., 0., 0.), 0., 0.)
    m.odom(1.25, (0., 0., 0.), 0., 0.)
    m.image_stamp = m.scan_stamp = 1.25
    m.points = np.empty((0, 2))
    return m


def cmd(m, t=1.25):
    return m.command(t, 0., 0., math.inf)


def test_three_distinct_green_frames_without_ambiguity(race):
    green = {'traffic_light_green'}
    race.detections(.8, green)
    race.detections(.9, green | {'traffic_light_red'})
    for t in (1., 1., 1.1):
        race.detections(t, green)
    assert cmd(race) == (0., 0., 'wait_green')
    race.detections(1.2, green)
    assert cmd(race)[2] == 'accelerate'
    assert cmd(race, 1.3)[0] > 0


def test_real_start_needs_red_then_green(race):
    race.red_confirmed = False
    for t in (1., 1.1, 1.2):
        race.detections(t, {'traffic_light_green'})
    assert cmd(race)[2] == 'wait_green'
    for t in (1.3, 1.6, 1.9, 2.2):
        race.detections(t, {'traffic_light_red'})
    assert race.red_confirmed
    for t in (2.3, 2.36, 2.42):
        race.detections(t, {'traffic_light_green'})
    race.scan_stamp = race.image_stamp = race.odom_stamp = 2.42
    assert cmd(race, 2.42)[2] == 'accelerate'


def test_boot_127_stationary_ekf_during_arm(race):
    race = MissionManager(race.p, supervised_start=True)
    race.odom(1.25, (0., 0., 0.), 0., 0.)
    race.image_stamp = race.scan_stamp = 1.25
    race.points = np.empty((0, 2))
    assert not race.release
    for t in (1., 1.1, 1.2):
        race.detections(t, {'traffic_light_green'})
    assert cmd(race)[2] == 'wait_green' and race.can_release
    for dt, x, vx in [(.430508, -.000605, .0050529), (.531447, -.000857, .0049872),
                      (.632515, -.001030, .0050807), (.734491, -.001120, .0050397)]:
        t = 1. + dt
        race.odom(t, (x, 0., 0.), vx, -.001)
        race.scan_stamp = race.image_stamp = t
        race.detections(t, {'traffic_light_green'})
        assert race.stationary is None
        assert cmd(race, t) == (0., 0., 'wait_green') and race.can_release
    race.release = True
    assert cmd(race, t+.02)[2] == 'accelerate'
    race.change('brake_hold')
    race.odom(t+.1, (0., 0., 0.), .0050807, -.001)
    assert race.stationary is None


def test_unsupervised_start_still_requires_standstill(race):
    for t in (1., 1.1, 1.2):
        race.detections(t, {'traffic_light_green'})
    race.odom(1.3, (0., 0., 0.), .0050807, -.001)
    assert cmd(race, 1.3) == (0., 0., 'wait_green')
    assert not race.can_release


def test_scan_glitch_in_gate_hold_keeps_gate_closed(race):
    race.start = .1
    race.change('gate_wait')
    race.gate_time = .1
    race.closed_at_stop = True
    race.stationary = .1
    race.seen_open = 4
    race.detections(1.25, {'barrier_open'})
    race.stop('invalid_scan')
    assert cmd(race)[2] == 'gate_wait'
    assert not race.can_release and not race.fault and not race.seen_open


@pytest.mark.parametrize('sensor', ['image', 'scan', 'odom', 'detector'])
def test_stale_data_needs_fresh_scans_and_standstill(race, sensor):
    race.start = 1.
    race.change('track')
    race.detections(1.25, set())
    setattr(race, sensor+'_stamp', .5)
    v, w, state = cmd(race)
    assert v == w == 0 and state == 'sensor_pause' and race.pause_reason.startswith('stale_')
    setattr(race, sensor+'_stamp', 1.25)
    assert cmd(race) == (0., 0., state)
    assert not race.can_release
    race.pause_since = -25.
    assert cmd(race)[2] == 'sensor_timeout'
    assert race.fault == 'sensor_timeout'


def test_gate_requires_closed_then_fresh_open_after_stop(race):
    race.start = .1
    race.change('to_gate')
    race.travel = 7.05
    road = np.zeros((152, 273, 3), np.uint8)
    road[102:110, 106:166] = 255
    assert line_distance(road, (136, 176), 200) == pytest.approx(.335)
    for t in (1., 1.1, 1.2):
        race.detections(t, {'barrier_closed'})
        race.image(t, SimpleNamespace(road=road), SimpleNamespace(origin=(136, 176), SCALE=200))
    assert cmd(race)[2] == 'to_gate'
    race.travel += .17
    assert .04 < cmd(race)[0] < .12
    race.travel += .03
    assert cmd(race) == (0., 0., 'gate_wait')
    for t in np.arange(1.35, 2.45, .1):
        race.odom(t, (0., 0., 0.), 0., 0.)
        race.scan_stamp = race.image_stamp = t
        race.detections(t, set())
        assert cmd(race, t) == (0., 0., 'gate_wait')
    for i in range(5):
        t += .1
        race.odom(t, (0., 0., 0.), 0., 0.)
        race.scan_stamp = race.image_stamp = t
        race.detections(t, {'barrier_open'})
        result = cmd(race, t)
        if i < 4:
            assert result == (0., 0., 'gate_wait')
    assert result[2] == 'gate_cross'
    race.detections(t+.01, {'barrier_closed'})
    assert cmd(race, t+.01) == (0., 0., 'gate_closed')


def test_moving_in_hold_is_a_fault(race):
    race.start = 1.
    race.change('brake_hold')
    for t in (1.3, 1.5, 1.6):
        race.odom(t, (0., 0., 0.), 0., 0.)
    race.odom(1.7, (.006, 0., 0.), .06, 0.)
    assert cmd(race, 1.7) == (0., 0., 'hold_drift')


def test_finish_does_not_restart(race):
    race.start = 1.
    race.change('cross_line')
    race.finish = race.travel
    race.detections(1.25, set())
    assert cmd(race) == (0., 0., 'done')
    race.detections(1.35, {'traffic_light_green'})
    assert cmd(race, 1.35) == (0., 0., 'done')


@pytest.mark.parametrize('phase,limit,fault', [
    ('to_gate', 'gate_limit_m', 'missing_stop_line'),
    ('finish', 'finish_limit_m', 'missing_finish'),
])
def test_missing_landmark_limits_distance(race, phase, limit, fault):
    race.start = .1
    race.change(phase)
    race.travel += race.p[limit] + .01
    race.detections(1.25, set())
    assert cmd(race) == (0., 0., fault)


def test_hardware_release_requires_current_signal(race):
    race.release = False
    for t in (1., 1.1, 1.2):
        race.detections(t, {'traffic_light_green'})
    assert cmd(race) == (0., 0., 'wait_green')
    assert race.can_release and race.start is None
    race.detections(1.26, set())
    race.release = True
    assert cmd(race, 1.26) == (0., 0., 'wait_green')


def test_scan_recovery_requires_new_green_then_verified_standstill(race):
    scan = SimpleNamespace(ranges=np.full(720, 2.), angle_min=-math.pi,
                           angle_increment=math.pi/360, range_min=.05, range_max=16.)
    green = {'traffic_light_green'}
    race.release = False
    for t in (1., 1.1, 1.2):
        race.detections(t, green)
    assert cmd(race)[2] == 'wait_green' and race.can_release
    scan.ranges[22] = -math.inf
    race.scan(1.26, scan)
    assert cmd(race, 1.26) == (0., 0., 'invalid_scan')
    assert not race.can_release
    scan.ranges[22] = 2.
    for t in (1.3, 1.4, 1.5):
        race.odom(t, (0., 0., 0.), 0., 0.)
        race.image_stamp = t
        race.scan(t, scan)
        race.detections(t, green)
        assert cmd(race, t) == (0., 0., 'wait_green') and not race.can_release
    race.release = True
    for t in (1.51, 1.56):
        race.detections(t, green)
        assert cmd(race, t) == (0., 0., 'wait_green')
    race.detections(1.61, green)
    assert cmd(race, 1.61)[2] == 'wait_green'
    race.detections(1.62, green)
    assert cmd(race, 1.62)[2] == 'accelerate'
    race.resume_sensors = False
    scan.ranges[22] = -math.inf
    race.scan(1.62, scan)
    scan.ranges[22] = 2.
    race.scan(1.72, scan)
    assert cmd(race, 1.72) == (0., 0., 'sensor_pause') and not race.can_release
    for t in (1.8, 1.9, 2., 2.1):
        race.odom(t, (0., 0., 0.), 0., 0.)
        race.image_stamp = t
        race.detections(t, set())
        race.scan(t, scan)
        assert cmd(race, t) == (0., 0., 'sensor_pause')
    assert race.can_release
    race.resume_sensors = True
    assert cmd(race, 2.11)[0] > 0


def test_closed_without_open_never_resumes(race):
    race.start = .1
    race.change('gate_wait')
    race.gate_time = .1
    race.closed_at_stop = True
    race.stationary = .1
    for t in (1., 1.1, 1.2, 1.25):
        race.detections(t, {'barrier_open', 'barrier_closed'})
    assert cmd(race) == (0., 0., 'gate_wait')
    assert not race.can_release


def test_lost_lane_needs_reacquisition_and_hold(race):
    race.start = 1.
    race.change('track')
    race.detections(1.25, set())
    race.resume_sensors = False
    assert race.command(1.25, None, None, math.inf) == (0., 0., 'sensor_pause')
    assert race.pause_reason == 'lost_lane' and not race.fault
    scan = SimpleNamespace(ranges=np.full(720, 2.), angle_min=-math.pi,
                           angle_increment=math.pi/360, range_min=.05, range_max=16.)
    for t in (1.35, 1.45, 1.55):
        race.odom(t, (0., 0., 0.), 0., 0.)
        race.scan(t, scan)
        race.image_stamp = t
        race.detections(t, set())
        assert race.command(t, None, None, math.inf) == (0., 0., 'sensor_pause')
        assert not race.can_release
    assert cmd(race, 1.56) == (0., 0., 'sensor_pause') and not race.can_release
    race.odom(1.65, (0., 0., 0.), 0., 0.)
    assert cmd(race, 1.65) == (0., 0., 'sensor_pause') and race.can_release
    race.resume_sensors = True
    assert cmd(race, 1.67)[0] > 0


def test_blank_frame_does_not_refresh_camera(race):
    race.start = 1.
    race.change('track')
    race.camera_fault = 'camera_covered'
    for t in (1.4, 1.55, 1.64, 1.66):
        race.scan_stamp = race.odom_stamp = t
        race.detections(t, set())
        result = cmd(race, t)
        if t < 1.65:
            assert result[0] > 0
    assert result == (0., 0., 'sensor_pause')
    assert race.pause_reason == 'camera_covered'


def test_no_release_from_planned_stop_without_target(race):
    race.start = .1
    race.change('brake_hold')
    race.stationary = race.braked_at = .1
    race.scan_stamp = race.image_stamp = race.odom_stamp = 2.
    race.detections(2., set())
    assert race.command(2., None, None, math.inf) == (0., 0., 'brake_hold')
    assert not race.can_release
    assert cmd(race, 2.01)[2] == 'track'
