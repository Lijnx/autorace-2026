"""Regression cases from the AutoRace 2026 camera and forward-facing scan."""
import math
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from robocar_lane.control import Steering, front_range, stop_reason
from robocar_lane.vision import LaneDetector


HERE = Path(__file__).resolve().parent
PARAMS = yaml.safe_load(
    (HERE.parent / 'config' / 'lane.yaml').read_text()
)['lane_follower']['ros__parameters']


@pytest.fixture(scope='module')
def detector():
    k = [203.86246, 0, 320, 0, 203.86248, 240, 0, 0, 1]
    return LaneDetector(k, [0.] * 5, PARAMS)


def frame(name):
    return cv2.imread(str(HERE / 'frames' / (name + '.png')))


@pytest.mark.parametrize('name', ['start', 'brake', 'bumps'])
def test_straight_despite_transverse_markings(detector, name):
    assert abs(detector.detect(frame(name)).error) < .015


def test_start_mat_highlight_does_not_replace_white_tape(monkeypatch):
    profile = yaml.safe_load((HERE.parent/'config/race_robot.yaml').read_text())
    params = {**PARAMS, **profile['lane_follower']['ros__parameters']}
    params.pop('paired_lane_width_m')  # Test the brightness guard in isolation.
    detector = LaneDetector([240., 0, 312, 0, 242., 233, 0, 0, 1], [], params)
    road = np.zeros((*detector.map.shape[:2], 3), np.uint8)
    # Boot 121: both tape components and a reflection next to the yellow tape.
    cv2.line(road, (92, 0), (75, 120), (60, 170, 230), 4)
    cv2.line(road, (196, 0), (208, 116), (210, 210, 210), 4)
    road[:76, 97:113] = (142, 145, 130)
    monkeypatch.setattr(cv2, 'remap', lambda *args: road)
    assert detector.detect(road).white[40, 100]
    result = detector.detect(road, start=True)
    assert not result.white[40, 100] and result.yellow.any() and result.white.any()
    assert -.06 < result.error < 0


def test_first_bend_white_patch_next_to_yellow(monkeypatch):
    # Boot 123, MCAP 1798427596132998346 ns, ground projection during lost_lane.
    road = frame('turn123_road')
    monkeypatch.setattr(cv2, 'remap', lambda *args: road)
    profile = yaml.safe_load((HERE.parent/'config/race_robot.yaml').read_text())
    params = {**PARAMS, **profile['lane_follower']['ros__parameters']}
    k = [240., 0, 312, 0, 242., 233, 0, 0, 1]
    original = LaneDetector(k, [], dict(params, paired_lane_width_m=[])).detect(road)
    assert original.error is None
    result = LaneDetector(k, [], params).detect(road)
    assert .04 < result.error < .09
    assert result.yellow.any() and not result.white[:, :100].any()
    assert np.array_equal(result.white[:, 150:], original.white[:, 150:])


def test_steers_back_after_left_displacement(detector):
    # 8 cm left of centre, parallel to the lane.
    error = detector.detect(frame('offset')).error
    assert error == pytest.approx(-.08, abs=.015)
    assert Steering(PARAMS).update(error, 10.) < 0


def test_inner_boundary_out_of_view(detector):
    lane = detector.detect(frame('bend'))
    assert not lane.yellow.any() and lane.white.any()
    assert .04 < lane.error < .14
    assert detector.detect(frame('zig')).error > .05


@pytest.mark.parametrize('name', ['final_bend', 'final_squares'])
def test_white_squares_are_not_a_second_tape(detector, name):
    lane = detector.detect(frame(name), finish=True)
    assert not lane.yellow.any() and lane.white.any()
    assert .07 < lane.error < .14


def test_rejects_occlusion_and_wrong_way(detector):
    assert detector.detect(np.zeros_like(frame('start'))).target is None
    assert detector.detect(frame('start')[:, ::-1]).target is None
    assert detector.detect(frame('bend')[:, ::-1]).target is None


def test_forward_sector_straddles_scan_endpoints():
    scan = SimpleNamespace(angle_min=-math.pi, angle_increment=2 * math.pi / 719,
                           range_min=.05, range_max=12., ranges=[math.inf] * 720)

    def nearest():
        return front_range(scan, PARAMS['laser_yaw'], PARAMS['front_half_angle'])

    scan.ranges[360] = .12  # behind the robot
    assert nearest() == math.inf
    scan.ranges[-1] = .28
    assert nearest() == pytest.approx(.28)
    scan.ranges[0] = .19
    assert nearest() == pytest.approx(.19)
    scan.ranges[-1] = -math.inf
    assert nearest() == 0.
    scan.ranges = [math.nan] * 720
    assert nearest() is None


def test_watchdog_and_obstacle_hysteresis():
    def check(image=4.9, scan=4.9, error=.03, distance=math.inf, blocked=False):
        return stop_reason(5., image, scan, error, distance, PARAMS, blocked)

    assert check() is None
    assert check(image=4.59) == 'stale_camera'
    assert check(image=5.1) == 'stale_camera'
    assert check(error=None) == 'lost_lane'
    assert check(scan=4.5) == 'stale_scan'
    assert check(distance=None) == 'invalid_scan'
    assert check(distance=.349) == 'obstacle'
    assert check(distance=.351, blocked=True) == 'obstacle'
    assert check(distance=.42, blocked=True) is None


def test_integrator_uses_camera_time_and_does_not_wind_up():
    steering = Steering(dict(PARAMS, ki=1.))
    for i in range(20):
        assert steering.update(.25, .1 * i) == pytest.approx(.30)
    assert steering.update(0., 2.) == pytest.approx(0.)
    steering.update(.05, 2.1)
    assert steering.update(.05, 2.3) == pytest.approx(.115)
    assert steering.update(0., 3.) == pytest.approx(0.)


def test_derivative_does_not_kick_after_reset():
    steering = Steering(dict(PARAMS, kd=.1))
    steering.update(.05, 2.)
    assert steering.update(0., 2.1) < 0
    steering.reset()
    assert steering.update(.05, 2.2) == pytest.approx(.1)
