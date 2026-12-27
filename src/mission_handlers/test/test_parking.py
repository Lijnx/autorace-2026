"""Parking decisions without Gazebo, world coordinates, or a running ROS graph."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from lidar_perception.roadworks import absolute, relative
from mission_handlers.mission.mission_manager import MissionManager
from mission_handlers.parking.station import Parking, bay_edge, camera_occupied, lane_axis


@pytest.fixture
def params():
    root = Path(__file__).resolve().parents[2] / 'robocar_lane' / 'config'
    p = {}
    for name in ('lane', 'race'):
        p.update(yaml.safe_load((root / (name+'.yaml')).read_text())['lane_follower']['ros__parameters'])
    p['parking'] = True
    return p


@pytest.fixture
def scan():
    return SimpleNamespace(ranges=np.full(720, math.inf), angle_min=-math.pi,
                           angle_increment=math.pi/360, range_min=.05, range_max=12.)


def test_white_axis_and_apron_edge(params):
    detector = SimpleNamespace(SCALE=200, origin=(136, 176))
    white = np.zeros((152, 273), np.uint8)
    assert lane_axis(white, detector) is None
    white[:, 201:207] = 255
    assert lane_axis(white, detector) == pytest.approx((0., .325))
    park = Parking(params)
    for _ in range(2):
        park.approach((1., 2., .7), white, detector)
    assert park.origin is None
    park.approach((1., 2., .7), white, detector)
    assert park.origin == pytest.approx((1., 2., .7))
    road = np.zeros((*white.shape, 3), np.uint8)
    road[50:140, 5:32] = (120, 80, 30)
    assert bay_edge(road, detector, (0., 0., 0.)) == pytest.approx(.18, abs=.015)


@pytest.mark.parametrize('occupied', [0, 1])
def test_camera_windows_and_consensus(params, occupied):
    detector = SimpleNamespace(p=params, distortion=np.array([]),
                               k=np.array([[204., 0, 320.], [0, 204., 240.], [0, 0, 1.]]))
    park = Parking(params)
    park.origin = (0., 0., 0.)
    pose = 0., 0., .65
    frame = np.zeros((480, 640, 3), np.uint8)
    center = park.cells[occupied]
    x, y, _ = relative((center, .815, 0.), pose)
    u = round(320-204*y/(x-.065))
    frame[182:218, u-9:u+9] = (0, 170, 0)
    road = np.zeros((152, 273, 3), np.uint8)
    detector.origin, detector.SCALE = (136, 176), 200
    for i in range(3):
        park.image(pose, road, frame, detector)
        park.scan(pose, np.tile((x, y), (8, 1)))
        assert park.select(10.+.1*i) == (i == 2)
    assert park.cell == 1-occupied and park.source == 'camera+lidar'
    frame[182:216] = 0
    assert camera_occupied(frame, detector, pose, park.cells, .815, False) is None


def test_ambiguous_cells_and_intermittent_lidar(params):
    park = Parking(params)
    park.origin = (0., 0., 0.)
    for t in (0., 1., 2., 4.):
        park.scan(park.origin, np.repeat([[.44, .8], [.98, .8]], 6, axis=0))
        assert not park.select(t)
    assert park.select(6.) and park.source == 'skip' and park.cell is None
    assert park.motion('park_align', park.origin, False)[0] == 'park_return'
    park = Parking(params)
    park.origin = (0., 0., 0.)
    # Number of returns in run-20261225-112336. Four alone do not confirm a box.
    for i, count in enumerate([6, 6, 4, 6, 6, 5]):
        park.scan(park.origin, np.tile((.48, .81), (count, 1)))
        assert park.select(i*.6) == (i == 5)
    assert park.source == 'lidar' and park.cell == 1


def test_survey_rechecks_while_waiting_for_guided(params):
    p = dict(params, parking_lidar_s=.5)
    park = Parking(p)
    park.origin = (0., 0., 0.)
    for i in range(6):
        park.scan(park.origin, np.tile((.48, .81), (6, 1)))
        park.camera.append(None)
        assert park.select(i*.1) == (i == 5)
    # C1 returned 3-4 points intermittently after a stable choice on 112336.
    park.scan(park.origin, np.tile((.48, .81), (3, 1)))
    assert park.select(.6) and park.cell == 1
    park.scan(park.origin, np.repeat([[.48, .81], [.98, .81]], 6, axis=0))
    assert not park.select(.7) and park.cell is None
    for i in range(3):
        park.camera.append(1)
        park.scan(park.origin, np.tile((.48, .81), (6, 1)))
        assert not park.select(.8+.1*i)
    assert park.select(6.) and park.source == 'skip'
    park.camera.clear()
    assert park.select(6.1) and park.cell is None


def test_survey_needs_fresh_scans_after_dropout(params):
    park = Parking(params)
    park.origin = (0., 0., 0.)
    for i in range(3):
        park.scan(park.origin, np.tile((.48, .81), (6, 1)))
        park.camera.append(0)
    assert park.select(1.)
    park.reset_observations()
    assert not park.select(7.) and park.cell is None


@pytest.mark.parametrize('cell', [0, 1])
def test_reverse_to_lane_in_arbitrary_odom_frame(params, cell):
    park = Parking(params)
    park.origin = (3.2, -.9, 2.94)
    park.cell = cell
    pose = absolute((0., .02, .65), park.origin)
    phase = 'park_align'
    stopped = reversed_out = False
    for _ in range(2200):
        phase, v, w = park.motion(phase, pose, False)
        assert abs(v) <= .10 and abs(w) <= .30
        if phase == 'park_hold':
            assert v == w == 0.
            x, y, yaw = relative(pose, park.origin)
            assert x == pytest.approx(park.cells[cell], abs=.03)
            assert y == pytest.approx(.855, abs=.01)
            stopped = True
            phase = 'park_reverse'
        if v < 0:
            assert phase == 'park_reverse' and stopped
            reversed_out = True
        if phase == 'lost_lane':
            assert v == w == 0.
            assert park.motion('park_return', pose, True)[0] == 'to_gate'
            break
        pose = absolute((v*.025, 0., w*.025), pose)
    else:
        pytest.fail('Did not return to the lane')
    assert reversed_out and abs(relative(pose, park.origin)[1]) < .02


def parked(p):
    m = MissionManager(p)
    m.start = 0.
    m.parking.origin = (0., 0., 0.)
    m.parking.cell = 0
    m.change('park_hold')
    return m


def tick(m, t, scan, depth=.855):
    m.odom(t, (.44, depth, math.pi/2), 0., 0.)
    m.image_stamp = m.detector_stamp = t
    m.scan(t, scan)
    return m.command(t, None, None, math.inf)


def test_verified_hold_blind_rear_recovery_and_obstacle(params, scan):
    m = parked(params)
    for i in range(25):
        assert tick(m, .1*i, scan) == (0., 0., 'park_hold')
    scan.ranges[300:420] = math.nan
    assert tick(m, 2.5, scan) == (0., 0., 'park_hold')
    assert not m.can_release
    scan.ranges[:] = math.inf
    for t in [2.6, 2.7]:
        assert tick(m, t, scan)[2] == 'park_hold'
    assert tick(m, 2.8, scan)[0] < 0
    scan.ranges[300:420] = math.nan
    assert tick(m, 2.9, scan) == (0., 0., 'sensor_pause')
    scan.ranges[:] = math.inf
    for t in [3., 3.1, 3.2]:
        result = tick(m, t, scan)
    assert result[0] < 0
    scan.ranges[360] = .12
    assert tick(m, 3.3, scan) == (0., 0., 'footprint')
    scan.ranges[:] = math.inf
    assert tick(m, 3.4, scan) == (0., 0., 'footprint')


def test_hold_drift_and_limits(params, scan):
    m = parked(params)
    for i in range(6):
        tick(m, .1*i, scan)
    assert tick(m, .6, scan, .845) == (0., 0., 'hold_drift')
    for change in (dict(parking_speed=.11), dict(parking_hold_s=1.99), dict(parking_depth_m=1.2)):
        with pytest.raises(ValueError):
            Parking(dict(params, **change))


def test_supervised_reverse_waits_for_guided(params, scan):
    m = parked(params)
    m.release = False
    for i in range(30):
        assert tick(m, .1*i, scan) == (0., 0., 'park_hold')
    assert m.can_release
    m.release = True
    assert tick(m, 3., scan) == (-.09, 0., 'park_reverse')


def test_imu_corrects_wheel_heading_and_keeps_signed_travel(params):
    # First Gazebo run: the true quarter turn was ~0.21 rad larger than /odom.
    station = Parking(params)
    station.update_heading((1., 2., 0.), 2.8)
    wheel = math.pi/2-.21
    imu = math.remainder(2.8+math.pi/2, math.tau)
    station.update_heading((1., 2., wheel), imu)
    station.update_heading(absolute((.85, 0., 0.), (1., 2., wheel)), imu)
    assert station.imu_pose == pytest.approx((1., 2.85, math.pi/2))
    station.update_heading((1., 2., wheel), imu)
    assert station.imu_pose == pytest.approx((1., 2., math.pi/2))


def test_missing_heading_pauses_only_simulated_parking(params, scan):
    m = parked(dict(params, parking_imu=True))
    m.change('park_reverse')
    assert tick(m, 1., scan) == (0., 0., 'sensor_pause')
    assert m.pause_reason == 'stale_imu'


def test_without_parking_direct_handoff_is_unchanged(params, scan):
    m = MissionManager(dict(params, parking=False))
    m.start = 0.
    m.change('roadworks')
    m.pair, m.side = (0., 0., 0.), 1
    m.odom(1., (1.22, 0., 0.), .1, 0.)
    m.image_stamp = m.detector_stamp = 1.
    m.scan(1., scan)
    assert m.command(1., 0., 0., math.inf) == (.15, 0., 'to_gate')
    assert m.gate_after == params['gate_after_m']
