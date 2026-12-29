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
from lane_vision.start import placement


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


def test_pitch_from_start_recovers_turn_on_boot_130():
    # 20261228T054451Z, cropped to the road; second frame at Hold + 1.8 s.
    k = [240.374, 0., 312.603, 0., 241.520, 233.031, 0., 0., 1.]
    d = [.003164, -.018277, -.000078, -.000591, .002395]
    profile = yaml.safe_load((HERE.parent/'config/race_robot.yaml').read_text())
    params = dict(PARAMS, **profile['lane_follower']['ros__parameters'])
    params.update(camera_xyz=[.065, -.00567, .09725], camera_pitch=.02182)
    start, hold = frame('start130'), frame('hold130')
    place = placement(start, k, d, params)
    assert place and not place.hint() and abs(place.pitch-.116) < .01
    assert abs(place.ahead) < .015
    assert placement(hold, k, d, params) is None
    assert placement(start[:, ::-1], k, d, params) is None
    assert LaneDetector(k, d, params).detect(hold).error is None
    lane = LaneDetector(k, d, dict(params, camera_pitch=place.pitch)).detect(hold)
    assert not lane.yellow.any() and lane.white.any() and abs(lane.error) < .05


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


def test_first_bend_white_fixing_without_yellow(monkeypatch):
    # Boot 135, 1798446648.936 s. The yellow tape is washed out at the bump.
    road = frame('turn135_road')
    monkeypatch.setattr(cv2, 'remap', lambda *args: road)
    profile = yaml.safe_load((HERE.parent/'config/race_robot.yaml').read_text())
    params = {**PARAMS, **profile['lane_follower']['ros__parameters']}
    k = [240., 0, 312, 0, 242., 233, 0, 0, 1]
    original = LaneDetector(k, [], dict(params, paired_lane_width_m=[])).detect(road)
    assert original.error is None and not original.yellow.any()
    assert original.white[:, :90].any()
    detector = LaneDetector(k, [], params)
    result = detector.detect(road)
    assert .07 < result.error < .10 and not result.white[:, :90].any()
    assert np.array_equal(result.white[:, 100:], original.white[:, 100:])
    road[:, 100:] = 0  # The fixing by itself must not steer the robot.
    assert detector.detect(road).error is None


@pytest.mark.parametrize('name, expected', [('gate141_road', -.10), ('gate146_road', -.09)])
def test_gate_bend_divider_or_glare_by_tracked_yellow(monkeypatch, detector, name, expected):
    from mission_handlers.mission.mission_manager import MissionManager

    p = PARAMS.copy()
    for profile in ('race', 'race_robot'):
        p.update(yaml.safe_load((HERE.parent/f'config/{profile}.yaml').read_text())
                 ['lane_follower']['ros__parameters'])
    det = LaneDetector(detector.k, [], p)
    race = MissionManager(p)
    race.start = 1.
    race.change('to_gate')
    # Boot 141, frame 645 after TO_GATE: a divider between two yellow edges.
    # Boot 146, frame 488: glare on the road to the right of the yellow tape.
    road = frame(name)
    monkeypatch.setattr(cv2, 'remap', lambda *args: road)
    raw = det.detect(road)
    assert raw.error is None and raw.white.any()
    race.edges.retry_yellow(0., raw, det, p)
    assert raw.error is None  # No tracked yellow yet.
    if name == 'gate141_road':
        labels = cv2.connectedComponents(raw.yellow)[1]
        inner = labels == labels[:, ::-1][0, raw.yellow[0, ::-1].argmax()]
    for i in range(5):
        t = 1.+i*.2
        race.odom(t, (.02*i, 0., 0.), .1, 0.)
        lane = det.detect(road)
        if i < 4:
            if name == 'gate141_road':
                lane.yellow[~inner] = 0
            lane.white[:] = 0
            det.select_target(lane)
        race.image(t, lane, det)
    assert lane.error == pytest.approx(expected, abs=.01)
    assert not lane.white.any() and not race.edges.samples['white']
    race.detections(t, set())
    race.scan_stamp = t
    race.points = np.empty((0, 2))
    yaw = Steering(p).update(lane.error, t)
    v, w, state = race.command(t, lane.error, yaw, math.inf)
    assert state == 'to_gate' and v > 0 and w < 0
    race.points = np.array([[.15, 0.]])
    assert race.command(t+.02, lane.error, yaw, math.inf) == (0., 0., 'footprint')


def test_gate_bend_new_far_end_on_boot_179(monkeypatch, detector):
    from mission_handlers.mission.mission_manager import MissionManager
    from mission_handlers.mission.recovery import rotation

    p = PARAMS.copy()
    for profile in ('race', 'race_robot'):
        p.update(yaml.safe_load((HERE.parent/f'config/{profile}.yaml').read_text())
                 ['lane_follower']['ros__parameters'])
    det = LaneDetector(detector.k, [], p)
    road = frame('gate179_road')
    monkeypatch.setattr(cv2, 'remap', lambda *args: road)
    # Three previous yellow inner edges, every third row of the projection.
    history = [
        ((.0265, -.0004, -.0500), 42, [117, 115, 113, 110, 109, 108, 106, 102, 102, 99, 96,
                                      95, 93, 91, 90, 87, 87, 85, 83, 82, 80, 80, 79, 77, 76]),
        ((.0497, -.0022, -.0887), 45, [114, 112, 111, 109, 107, 107, 103, 102, 99, 97, 96,
                                      94, 92, 90, 88, 87, 85, 84, 82, 81, 80, 79, 77, 76]),
        ((.0726, -.0046, -.1206), 51, [112, 111, 109, 108, 104, 103, 101, 98, 98, 96, 94,
                                      91, 89, 88, 86, 85, 84, 82, 81, 80, 78, 78, 77]),
    ]
    for phase, shift in [('to_gate', 0.), ('to_gate', .20), ('finish', 0.)]:
        race = MissionManager(p)
        race.change(phase)
        for pose, top, cols in history:
            pixels = np.column_stack((cols, top + 3*np.arange(len(cols))))
            points = (det.origin-pixels)[:, ::-1]/det.SCALE
            mapped = points @ rotation(pose[2]).T + pose[:2] + [0., shift]
            race.edges.samples['yellow'].append((pose[0], mapped))
        race.odom(1., (.1448, -.0169, -.2384), .12, -.24)
        race.travel = .146
        lane = det.detect(road)
        assert lane.error is None
        race.image(1., lane, det)
        if phase == 'to_gate' and not shift:
            assert lane.error == pytest.approx(-.10, abs=.01)
            assert not lane.white.any()
        else:
            assert lane.error is None


def test_gate_line_rejects_glare_on_boot_147(detector):
    from mission_handlers.stop_line.stop_line_handler import line_distance

    # Frame 434 after TO_GATE: the old white mask completed a false triplet.
    road = frame('line147_road')
    assert line_distance(road, detector.origin, detector.SCALE, min_contrast=-255) == .545
    assert line_distance(road, detector.origin, detector.SCALE) is None
    road[84:92, 100:172] = 235
    assert line_distance(road, detector.origin, detector.SCALE) == .425


def test_gate_bend_keeps_possible_right_edge(detector):
    from mission_handlers.mission.recovery import EdgeHistory

    profile = yaml.safe_load((HERE.parent/'config/race_robot.yaml').read_text())
    p = profile['lane_follower']['ros__parameters']
    edges = EdgeHistory()
    edges.samples['yellow'].extend((s, None) for s in (0., .02, .04))
    lane = detector.detect(np.zeros_like(frame('start')))
    lane.yellow[:60, 75] = 255
    lane.white[:60, 150] = 255  # 37.5 cm, except at the far end of the curve.
    lane.white[0, 150] = 0
    lane.white[0, 151] = 255  # 38 cm is still a possible pair.
    edges.retry_yellow(.06, lane, detector, p)
    assert lane.white.any() and lane.error is None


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


def test_finish_bend_glare_on_boot_156(monkeypatch):
    from mission_handlers.mission.mission_manager import MissionManager

    p = PARAMS.copy()
    for config in ('race', 'race_robot'):
        cfg = yaml.safe_load((HERE.parent/'config'/f'{config}.yaml').read_text())
        p.update(cfg['lane_follower']['ros__parameters'])
    detector = LaneDetector([240., 0, 312, 0, 242., 233, 0, 0, 1], [], p)
    race = MissionManager(p)
    race.change('finish')
    # Ground projections and odometry relative to the gate on boot 156.
    for t, distance, name, pose in [
            (14.419, 2.0152, 'finish156_tape', (1.6349, .5459, 1.8401)),
            (14.685, 2.0543, 'finish156_bend', (1.6223, .5828, 1.9171)),
            (14.886, 2.0828, 'finish156_glare', (1.6114, .6092, 1.9826))]:
        road = frame(name)
        monkeypatch.setattr(cv2, 'remap', lambda *args: road)
        lane = detector.detect(road, finish=True)
        assert np.array_equal(lane.road, road)
        assert not lane.white[:76].any()
        if name == 'finish156_glare':
            assert lane.error is None and lane.white[:, :120].any()
        race.odom(t, pose, .13, .30)
        race.travel = distance
        race.image(t, lane, detector)
        assert .10 < lane.error < .14 and not lane.white[:, :120].any()
    race.change('cross_line')
    assert race.edges.samples['white']
    lane = detector.detect(road, finish=True)
    race.image(t+.05, lane, detector)
    assert .10 < lane.error < .14
    road[:] = 0
    lane = detector.detect(road, finish=True)
    race.image(t+.1, lane, detector)
    assert lane.error is None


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
