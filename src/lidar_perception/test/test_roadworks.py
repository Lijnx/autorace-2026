import math
from types import SimpleNamespace

import numpy as np

from lidar_perception.roadworks import blocked, scan_points, scan_quality


def test_inside_rear_swing_only():
    points = np.array([[-.17, -.145]])
    assert not blocked(points, .04, 0., .021)
    assert blocked(points, .04, .30, .021)
    assert not blocked(points, .04, -.30, .021)


def test_lap_coverage_and_real_c1_wrap():
    p = {'laser_yaw': math.pi, 'laser_x': -.13}
    scan = SimpleNamespace(ranges=np.full(720, 1.), angle_min=-math.pi,
                           angle_increment=math.pi/360, range_min=.05, range_max=16.)
    scan.ranges[300:420] = math.nan
    assert scan_quality(scan, p)[0] == ''
    assert scan_quality(scan, p, reverse=True)[0] == 'blind'
    scan.ranges[:54] = scan.ranges[-54:] = math.nan
    assert scan_points(scan, p) is not None
    scan.ranges[:60] = math.nan
    assert scan_quality(scan, p)[0] == 'blind'
    scan.ranges[:] = math.nan
    scan.ranges[::5] = 2.
    assert scan_quality(scan, p)[0] == 'sparse'
    scan.ranges[:] = 1.
    scan.ranges[400] = .00475
    assert scan_quality(scan, p)[0] == 'below_min'


def test_lap_uses_sweep_not_wide_sector():
    # 30 cm at 28 degrees: beside the straight path; same range at 0 is ahead.
    a = math.radians(28)
    assert not blocked(np.array([[.3*math.cos(a)-.13, .3*math.sin(a)]]), .3, 0., 0., lap=True)
    assert blocked(np.array([[.3-.13, 0.]]), .3, 0., 0., lap=True)
    assert blocked(np.array([[-.17, -.145]]), .04, .30, 0., lap=True)
    assert blocked(np.array([[.04, .09]]), .10, 0., 0., lap=True, slalom=True)


def test_reject_blind_sector_and_clipped_returns():
    p = {'laser_yaw': math.pi, 'laser_x': -.13}
    scan = SimpleNamespace(ranges=np.full(720, math.inf), angle_min=-math.pi,
                           angle_increment=math.pi/360, range_min=.05, range_max=12.)
    assert scan_points(scan, p).shape == (0, 2)
    scan.ranges[0] = .21
    assert blocked(scan_points(scan, p), .1, 0., .021)
    scan.ranges[0] = -math.inf
    assert scan_points(scan, p) is None
    scan.ranges[:60] = scan.ranges[-60:] = math.nan
    assert scan_points(scan, p) is None


def test_c1_keeps_adjacent_obstacle_and_raw_scan():
    p = {'laser_yaw': math.pi, 'laser_x': -.13}
    scan = SimpleNamespace(ranges=np.full(720, math.inf), angle_min=-math.pi,
                           angle_increment=2*math.pi/719, range_min=.05, range_max=16.)
    # Boot 112: 1 mm at indices 589–590, a 5.784 m return four bins later.
    scan.ranges[589:591] = .001
    scan.ranges[594:596] = 5.784
    assert scan_points(scan, p) is None
    p['filter_c1_outliers'] = True
    assert scan_points(scan, p).shape == (0, 2)
    scan.ranges[594:596] = math.inf
    assert scan_points(scan, p).shape == (0, 2)
    scan.ranges[588] = scan.range_min
    original = scan.ranges.copy()
    points = scan_points(scan, p)
    assert points.shape == (1, 2) and blocked(points, .3, 0., 0., lap=True)
    np.testing.assert_array_equal(scan.ranges, original)
    for bad in (0., -.001, -math.inf):
        scan.ranges[588] = bad
        assert scan_quality(scan, p)[0] == 'below_min'


def test_c1_boot_121_multiple_groups_and_front_cluster():
    p = {'laser_yaw': math.pi, 'laser_x': -.13, 'filter_c1_outliers': True}
    scan = SimpleNamespace(ranges=np.full(720, 2.), angle_min=-math.pi,
                           angle_increment=math.tau/719, range_min=.05, range_max=16.)
    # Red start 02:30:35 UTC, scans 54 and 113. Other bins are synthetic.
    scan.ranges[[204, 205, 221, 222, 527, 528, 702, 703]] = np.repeat(
        [.0035, .00275, .007, .013], 2)
    reason, share, _ = scan_quality(scan, p)
    assert not reason and share == 712/720
    scan.ranges[:] = 2.
    scan.ranges[707:711] = .00675
    assert scan_points(scan, p).shape == (0, 2)
    scan.ranges[711] = .24
    assert blocked(scan_points(scan, p), .3, 0., 0., lap=True)
    scan.range_min = .1
    assert scan_quality(scan, p)[0] == 'below_min'
    scan.range_min = .05
    scan.angle_increment = math.pi/180
    assert scan_quality(scan, p)[0] == 'below_min'


def test_c1_missing_rays_reduce_front_and_rear_coverage():
    p = {'laser_yaw': math.pi, 'laser_x': -.13, 'filter_c1_outliers': True}
    scan = SimpleNamespace(ranges=np.full(720, 2.), angle_min=-math.pi,
                           angle_increment=math.pi/360, range_min=.05, range_max=16.)
    scan.ranges[[718, 719, 0, 1]] = .0465
    reason, share, gap = scan_quality(scan, p)
    assert not reason and share == 716/720 and math.isclose(math.degrees(gap), 2.)
    scan.ranges[:60] = scan.ranges[-60:] = .006
    assert scan_quality(scan, p)[0] == 'blind'
    scan.ranges[:] = 2.
    scan.ranges[300:420] = .006
    assert not scan_quality(scan, p)[0]
    assert scan_quality(scan, p, reverse=True)[0] == 'blind'
    scan.ranges[:] = .006
    assert scan_quality(scan, p)[0] == 'sparse'
