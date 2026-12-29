"""Exercise the mission without a ROS clock, GPU or simulated referee."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from mission_handlers.mission.mission_manager import MissionManager
from mission_handlers.stop_line.stop_line_handler import line_distance
from lidar_perception.roadworks import absolute, block_pair, relative, update_blocks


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


def approach_128():
    """C1 at -3.30, -3.22 and -3.10 s before footprint. Only the box rays, in mm."""
    for start, left, right_start, right in (
        (27, [1730, 1730, 1737, 1737, 1738, 1737, 1737, 618, 618, 609, 609, 610, 611,
              611, 613, 615, 616, 616, 618, 619, 619, 619, 622, 625, 625, 627, 627,
              627, 628, 629, 631, 631, 633, 636, 636, 637, 640, 640, 641],
         -9, [1223, 1223, 1221, 1219, 1217, 1217, 1214, 1211, 1211, 1207, 1204, 1201,
          1201, 1198, 1196, 1196]),
        (28, [1727, 1727, 1727, 1727, 1727, 1719, math.inf, 604, 604, 601, 600, 600,
              601, 603, 603, 604, 607, 609, 609, 610, 612, 614, 614, 615, 617, 617,
              618, 619, 619, 622, 623, 625, 625, 627, 630, 630, 631, 631],
         -9, [1212, 1212, 1209, 1207, 1207, 1206, 1202, 1202, 1197, 1194, 1192, 1192,
          1189, 1188, 1184, 1184]),
        (26, [1709, 1709, 1717, 1717, 1717, 1719, 1719, 1707, math.inf, 593, 593, 590,
              591, 591, 592, 594, 596, 596, 598, 600, 600, 600, 601, 603, 603, 606,
              608, 608, 609, 611, 611, 613, 615, 618, 618, 619, 621, 623, 623, 624],
         -10, [1202, 1202, 1199, 1197, 1197, 1196, 1192, 1192, 1189, 1184, 1181, 1181,
          1178, 1174, 1174, 1161]),
    ):
        ranges = np.full(720, math.inf)
        ranges[start:start+len(left)] = np.array(left)/1000
        ranges[right_start + np.arange(len(right))] = np.array(right)/1000
        yield SimpleNamespace(ranges=ranges, angle_min=-math.pi, angle_increment=math.tau/719,
                              range_min=.05, range_max=16.)


@pytest.mark.parametrize('side', [1, -1])
def test_boot_128_measured_roadworks(race, side):
    profile = Path(__file__).resolve().parents[2] / 'robocar_lane/config/race_robot.yaml'
    race.p.update(yaml.safe_load(profile.read_text())['lane_follower']['ros__parameters'])
    race.start = 0.
    race.travel = 8.55
    race.change('track')
    for i, scan in enumerate(approach_128()):
        if side < 0:
            scan.ranges = scan.ranges[::-1]
        t = 1.35 + i*.1
        race.odom(t, (.01*i, 0., 0.), .1, 0.)
        race.scan(t, scan)
        assert block_pair(race.points, race.p) is None
        assert race.phase == ('track' if i < 2 else 'roadworks')
    assert race.side == side
    assert race.layout.near == pytest.approx((0., .587, 1.126), abs=.005)
    assert relative(race.pose, race.pair)[0] == pytest.approx(-.45, abs=.005)
    race.image_stamp = race.detector_stamp = t
    assert cmd(race, t)[2] == 'roadworks'
    # Kinematic continuation with a 0.04 rad registration error. The MCAP ends
    # before the first block; these subsequent points are modelled, not a replay.
    faces = np.array([(x + dx, sign*side*y)
                       for x, sign in ((0., 1), (.58, -1), (1.125, 1))
                       for dx in (0., .125) for y in np.linspace(.10, .275, 45)])
    x, y, yaw = relative(race.pose, race.pair)
    actual = (x+.01, y, yaw+side*.04)
    rate = 0.
    for step in range(450):
        t += .05
        race.odom(t, absolute((x, y, yaw), race.pair), .10, rate)
        race.image_stamp = race.detector_stamp = race.scan_stamp = t
        c, s = math.cos(actual[2]), math.sin(actual[2])
        race.points = (faces-actual[:2]) @ np.array([[c, -s], [s, c]])
        if step % 2 == 0:
            race.layout = update_blocks(race.points, race.pose, race.pair, side, race.layout)
        v, w, state = cmd(race, t)
        if state == 'to_gate':
            assert actual[0] > 1.125+.125+.213
            break
        assert state == 'roadworks' and v == .10 and abs(w) <= .30
        rate += max(-.0375, min(.0375, w-rate))
        delta = (v*.05, 0., rate*.05)
        x, y, yaw = absolute(delta, (x, y, yaw))
        actual = absolute(delta, actual)
    else:
        pytest.fail('Did not clear the last box')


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


@pytest.mark.parametrize('no_light,no_gate', [(False, True), (True, False), (True, True)])
def test_optional_signal_still_requires_release_lane_and_clear_path(race, no_light, no_gate):
    race.p.update(no_light=no_light, no_gate=no_gate)
    race.supervised_start = True
    race.release = race.red_confirmed = False
    race.detections(1.25, set())
    assert cmd(race) == (0., 0., 'wait_green')
    assert race.can_release == no_light
    race.release = True
    assert race.command(1.25, None, None, math.inf) == (0., 0., 'wait_green')
    assert race.wait_reason == 'lost_lane'
    race.points = np.array([[.15, 0.]])
    assert cmd(race) == (0., 0., 'wait_green')
    assert race.wait_reason == 'footprint'
    race.points = np.empty((0, 2))
    assert cmd(race)[2] == ('accelerate' if no_light else 'wait_green')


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
    # Same threshold as the hardware supervisor, also after braking.
    assert race.stationary == t+.1 and not race.held(1.)
    race.odom(t+.2, (0., 0., 0.), .02, -.001)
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


def gate_frame(race, t, distance):
    road = np.zeros((152, 273, 3), np.uint8)
    if distance is not None:
        end = 177 - round(distance*200)
        road[end-8:end, 106:166] = 220
    race.image(t, SimpleNamespace(road=road), SimpleNamespace(origin=(136, 176), SCALE=200))


def test_gate_line_needs_three_consecutive_consistent_positions(race):
    race.change('to_gate')
    race.travel = 6.
    for i, d in enumerate((.50, .52, .54, None, .48, .46)):
        gate_frame(race, 1.+i*.05, d)
        assert race.line_target is None
    gate_frame(race, 1.30, .47)
    assert race.line_target == pytest.approx(6.47)
    # Even without a flag the last reliable line remains a stopping target.
    race.travel = 6.335
    gate_frame(race, 1.35, None)
    race.detections(1.35, set())
    assert cmd(race, 1.35) == (0., 0., 'gate_wait')
    assert not race.closed_at_stop


@pytest.mark.parametrize('flag', ['barrier_closed', 'barrier_open'])
def test_gate_refinement_needs_recent_flag_in_search_zone(race, flag):
    race.change('to_gate')
    race.travel = race.gate_after-.01
    for t in (1., 1.1, 1.2):
        race.detections(t, {flag})
    assert not race.gate_visible(1.2) and not race.seen_closed
    race.travel = 4.2
    for i, d in enumerate((.49, .50, .51, .52, .53)):
        gate_frame(race, 1.21+i*.02, d)
    assert race.line_target == pytest.approx(4.70)
    race.detections(1.3, {flag})
    race.detections(1.4, set())
    assert not race.gate_visible(1.4)
    race.detections(1.5, {flag})
    assert race.gate_visible(1.5)
    gate_frame(race, 1.5, .54)
    assert race.line_target == pytest.approx(4.73)
    for t in (1.55, 1.60, 1.65):
        gate_frame(race, t, .62)
    assert race.line_target == pytest.approx(4.73)  # too far from the initial median
    assert not race.gate_visible(1.91)
    for t in (1.91, 1.95, 2.):
        gate_frame(race, t, .56)
    assert race.line_target == pytest.approx(4.73)
    race.travel = 4.46
    for t in (2.1, 2.2, 2.3):
        race.detections(t, {flag})
        gate_frame(race, t, .24)
    assert race.line_target == pytest.approx(4.73)  # frozen near the line


def gate_tick(race, t, label, distance=2., *, flag=None):
    scan = SimpleNamespace(ranges=np.full(720, 2.), angle_min=-math.pi,
                           angle_increment=math.tau/719, range_min=.05, range_max=16.)
    # C1 faces backwards. Place the flag in front, relative to the axle.
    scan.ranges[:12] = distance-race.p['laser_x']
    if not np.isfinite(distance):
        scan.ranges[:] = distance
    if flag is not None:
        start, mm = flag
        scan.ranges[np.arange(start, start+len(mm)) % 720] = np.asarray(mm)/1000
    race.odom(t, (0., 0., 0.), 0., 0.)
    race.image_stamp = t
    race.detections(t, {label} if label else set())
    race.scan(t, scan)
    return cmd(race, t)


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
    assert not race.closed_at_stop
    for i in range(10):
        assert gate_tick(race, 1.35+i*.1, 'barrier_closed', .266)[2] == 'gate_wait'
    assert race.closed_at_stop
    for i in range(31):
        t = 2.5+i*.1
        result = gate_tick(race, t, None if i == 17 else 'barrier_open')
        if i < 30:
            assert result == (0., 0., 'gate_wait')
    assert result[2] == 'gate_cross'
    race.detections(t+.01, {'barrier_closed'})
    assert cmd(race, t+.01) == (0., 0., 'gate_closed')


@pytest.mark.parametrize('obstacle', [.266, .346, float('nan')])
def test_gate_needs_continuous_clear_scans(race, obstacle):
    race.change('gate_wait')
    race.start = race.gate_time = 1.25
    for i in range(10):
        gate_tick(race, 1.35+.1*i, 'barrier_closed', .266)
    for i in range(60):
        result = gate_tick(race, 2.5+.1*i, 'barrier_open', obstacle if i == 28 else 2.)
        if i < 59:
            assert result == (0., 0., 'gate_wait')
    assert result[2] == 'gate_cross'


def test_gate_unknown_without_lidar_confirmation_stays_stopped(race):
    race.change('gate_wait')
    race.start = race.gate_time = 1.25
    for i in range(10):
        gate_tick(race, 1.35+.1*i, 'barrier_closed')
    for i in range(42):
        assert gate_tick(race, 2.5+.1*i, 'barrier_open' if i == 2 else None)[2] == 'gate_wait'
    for i in range(45):
        label = 'barrier_closed' if i == 25 else 'barrier_open'
        assert gate_tick(race, 6.7+.1*i, label) == (0., 0., 'gate_wait')
    assert not race.can_release


@pytest.mark.parametrize('flag,open_frame', [
    # C1 rays at +0.98 s (165) and +0.96 s (167) from GATE_WAIT, in mm.
    ((710, [345.5, 345.5, 345.5, 345.5, 346.25, 346.25, 346.75, 346.25, 346., 345.,
            345., 345.75, 346.75, 346.5, 347.25, 347.25]), None),
    ((705, [385.25, 385.25, 385.25, 385., 385., 384.75, 384.75, 384.75, 384.75,
            384.75, 384.5, 384.75, 384.75, 384.75, 384.75]), 0),
])
def test_gate_flag_leaves_camera_165_167(race, flag, open_frame):
    race.change('gate_wait')
    race.start = race.gate_time = 1.25
    for i in range(10):
        assert gate_tick(race, 1.35+.1*i, 'barrier_closed', flag=flag) == (0., 0., 'gate_wait')
    for i in range(30):
        label = 'barrier_open' if i == open_frame else None
        assert gate_tick(race, 2.5+.1*i, label) == (0., 0., 'gate_wait')
    assert gate_tick(race, 5.5, None)[2] == 'gate_cross'
    assert race.gate_release == 'lidar through flag zone'
    race.detections(5.51, {'barrier_closed'})
    assert cmd(race, 5.51) == (0., 0., 'gate_closed')


@pytest.mark.parametrize('event', ['one_scan', 'no_camera', 'movement', 'closed', 'invalid',
                                   'blind', 'stale', 'obstacle'])
def test_gate_lidar_release_interlocks(race, event):
    race.change('gate_wait')
    race.start = race.gate_time = 1.25
    for i in range(10):
        label = None if event == 'no_camera' else 'barrier_closed'
        distance = 2. if event == 'one_scan' and i != 9 else .266
        gate_tick(race, 1.35+.1*i, label, distance)
    for i in range(65):
        t = 2.5+.1*i
        if i == 28 and event == 'movement':
            race.odom(t-.01, (0., 0., 0.), .04, 0.)
        if i == 28 and event == 'stale':
            race.stop('stale_detector')
        label = 'barrier_closed' if event == 'closed' and i == 28 else None
        distance = math.inf if event == 'blind' else 2.
        if i == 28 and event in ('invalid', 'obstacle'):
            distance = math.nan if event == 'invalid' else .34
        result = gate_tick(race, t, label, distance)
        if event == 'obstacle' and i == 59:
            assert result[2] == 'gate_cross'
            return
        assert result == (0., 0., 'gate_wait') and not race.can_release


def test_gate_visible_from_roadworks_cannot_authorize_crossing(race):
    race.start = .1
    race.change('to_gate')
    race.travel = 1.8
    for t in (1., 1.05, 1.1):
        race.detections(t, {'barrier_closed'})
    race.travel = 6.7
    for t in (1.15, 1.20, 1.25):
        gate_frame(race, t, .31)
    race.travel += .175
    assert cmd(race) == (0., 0., 'gate_wait')
    assert not race.closed_at_stop
    for t in np.arange(1.35, 5., .1):
        assert gate_tick(race, t, 'barrier_open') == (0., 0., 'gate_wait')
    assert not race.closed_at_stop and not race.can_release


@pytest.mark.parametrize('line', [False, True])
def test_no_gate_ignores_stop_line_and_still_finishes(race, line):
    race.p['no_gate'] = True
    race.start = .1
    race.change('to_gate')
    race.travel = race.gate_limit-.25
    road = np.zeros((152, 273, 3), np.uint8)
    det = SimpleNamespace(origin=(136, 176), SCALE=200)
    if line:
        road[102:110, 106:166] = 255
    for t in (1., 1.1, 1.2):
        race.detections(t, set())
        race.image(t, SimpleNamespace(road=road), det)
    race.travel += .20
    assert race.line_target is None and cmd(race) == (.12, 0., 'to_gate')
    race.travel += .06
    assert cmd(race)[2] == 'finish'
    road[:] = 0
    for i in range(12):
        row = 80+8*(i % 2)
        road[row:row+8, 88+i*8:96+i*8] = 255
    for t in (1.3, 1.4):
        race.image(t, SimpleNamespace(road=road), det)
    assert cmd(race, 1.4)[2] == 'cross_line'
    race.travel = race.finish
    assert cmd(race, 1.45) == (0., 0., 'done')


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


def test_restart_of_odometry_preserves_position_and_course(race):
    race.odom(1.35, (1., 2., math.pi/2), 0., 0.)
    race.start = 1.35
    race.change('track')
    race.odom(1.45, (0., 0., 0.), 0., 0.)
    assert race.jumps == 1 and race.travel == 0.
    assert race.pause_reason == 'stale_odom' and not race.fault
    race.odom(1.55, (.01, 0., .02), .1, .2)
    assert race.pose == pytest.approx((1., 2.01, math.pi/2+.02))
    assert race.travel == pytest.approx(.01)


def test_recovery_tracks_only_a_measured_centerline(race):
    race.start = 1.
    race.change('track')
    race.p.update(lane_recovery_s=1.5, lane_recovery_speed=.1)
    det = SimpleNamespace(SCALE=200, origin=(136, 176))
    lane = SimpleNamespace(yellow=np.zeros((152, 273)), white=np.zeros((152, 273)), error=.03)
    lane.yellow[:130, 65] = lane.white[:130, 195] = 255
    for t in (1.25, 1.28, 1.31):
        race.image(t, lane, det)
    race.detections(1.31, set())
    assert race.command(1.31, None, None, math.inf) == (0., 0., 'sensor_pause')
    scan = SimpleNamespace(ranges=np.full(720, 2.), angle_min=-math.pi,
                           angle_increment=math.pi/360, range_min=.05, range_max=16.)
    for i in range(1, 17):
        t = 1.31+i/10
        race.odom(t, (0., 0., 0.), 0., 0.)
        race.scan(t, scan)
        race.image_stamp = t
        race.detections(t, set())
        v, w, state = race.command(t, None, None, math.inf)
        if i < 15:
            assert v == w == 0 and state == 'sensor_pause'
    assert v == .1 and 0 < w <= .3 and state == 'track'
    assert race.history.target((.6, 0., 0.), t, race.p) is None
    assert race.history.target(race.pose, t+4., race.p) is None
    race.camera_fault = 'camera_covered'
    assert race.command(t+.02, None, None, math.inf) == (0., 0., 'sensor_pause')
    race.stop('invalid_scan')
    assert not race.history.frames


def test_post_slalom_edges_follow_odometry_and_reject_glare(race):
    profile = Path(__file__).resolve().parents[2]/'robocar_lane/config/race_robot.yaml'
    race.p.update(yaml.safe_load(profile.read_text())['lane_follower']['ros__parameters'])
    race.change('to_gate')
    det = SimpleNamespace(SCALE=200, origin=(136, 176))
    det.select_target = lambda lane: setattr(lane, 'error', 0. if lane.white.any() else None)

    def observe(i, glare=False, tape=True):
        t = 1.25+i*.1
        race.travel = .02*i
        race.odom(t, (0., .02*i, math.pi/2), .1, 0.)
        lane = SimpleNamespace(error=.25 if glare else 0.,
                               yellow=np.zeros((152, 273), np.uint8),
                               white=np.zeros((152, 273), np.uint8))
        if tape:
            lane.white[:125, 200:206] = 255
        if glare:
            lane.white[:100, 125:133] = 255
        race.image(t, lane, det)
        return lane

    for i in range(5):
        observe(i)
    lane = observe(5, glare=True)
    assert lane.error == 0. and not lane.white[:, :140].any()
    assert observe(6, glare=True, tape=False).error is None
    assert race.edges.samples['white']
    race.stop('stale_odom')
    assert not race.edges.samples['white']
    observe(7)
    race.change('gate_wait')
    assert not race.edges.samples['white']
