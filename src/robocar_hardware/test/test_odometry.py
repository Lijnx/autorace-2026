from dataclasses import replace
import json
import math
from types import SimpleNamespace
from unittest.mock import Mock

from ardupilot_msgs.msg import Status
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
import pytest
from robocar_runtime.core import APClock, wrap

from robocar_hardware import measure
from robocar_hardware.odometry import Sample, sample, summarize


ZERO = Sample(10**9, 10**9, 0., 0., 0., 0., 0., 0., 0.)


@pytest.mark.parametrize('angle', [90, -90, 360, -360])
def test_unwrap_turns_and_integrate_actual_intervals(angle):
    rows = []
    for i in range(41):
        ms = i * 100 + (i % 2) * 20
        stamp = 10**9 + ms * 10**6
        yaw = wrap(math.radians(175 + angle * ms/4000))
        rows.append(replace(ZERO, stamp_ns=stamp, twist_ns=stamp, yaw_rad=yaw,
                            wz_rad_s=math.radians(angle)/4))
    result = summarize(rows, turn_deg=angle)
    assert result['turn_error_deg'] == pytest.approx(0)
    assert result['gyro_deg'] == pytest.approx(angle)
    assert result['peak_abs_yaw_minus_gyro_deg'] < 1e-10
    assert result['max_gap_s'] == pytest.approx(.12)


def test_enu_and_signed_displacement_in_initial_frame():
    pose = PoseStamped().pose
    pose.orientation.z = pose.orientation.w = math.sqrt(.5)
    twist = TwistStamped().twist
    twist.linear.y = -0.1
    rows = []
    for i in range(11):
        pose.position.x, pose.position.y = 20 - .001*i, -5 - .099*i
        stamp = 10**9 + i * 10**8
        rows.append(sample(stamp, stamp, pose, twist, .01, enu=True))
    assert rows[-1].vx_m_s == pytest.approx(-.1)
    assert rows[-1].vy_m_s == pytest.approx(0.)
    result = summarize(rows, distance_m=-1)
    assert result['forward_m'] == pytest.approx(-.99)
    assert result['left_m'] == pytest.approx(.01)
    assert result['distance_error_pct'] == pytest.approx(1)
    twist.angular.z = math.nan
    with pytest.raises(ValueError):
        sample(stamp, stamp, pose, twist, .01, enu=True)


def test_stationary_excursion_visible_even_when_heading_recovers():
    rows = [replace(ZERO, stamp_ns=10**9+i*10**8, twist_ns=10**9+i*10**8,
                    yaw_rad=math.radians(yaw)) for i, yaw in enumerate([0, 10, 0])]
    result = summarize(rows)
    assert result['drift_deg_per_min'] == pytest.approx(0.)
    assert result['peak_abs_yaw_minus_gyro_deg'] == pytest.approx(10.)


@pytest.mark.parametrize('change', [dict(stamp_ns=10**9), dict(twist_ns=10**9-1),
                                    dict(stamp_ns=1_500_000_001), dict(x_m=.6), dict(yaw_rad=1.1)])
def test_discontinuities(change):
    normal = replace(ZERO, stamp_ns=1_100_000_000, twist_ns=1_100_000_000)
    with pytest.raises(ValueError):
        summarize([ZERO, replace(normal, **change)])


def test_stand_jump_keeps_rejected_samples(capsys):
    # First two DDS pairs on the stationary stand, 24 Dec 2026 08:53:16 UTC.
    rows = [
        Sample(435960271000, 435960328000, -6276.39208984375, 1736.9439697265625,
               -1.8460007346183087, -.0026371071383364253, -21.90954191313202,
               2.871965989470482e-06, .045203037),
        Sample(436065205000, 436065287000, -6278.90380859375, 1737.6524658203125,
               -1.8459399056315893, -.002756387442393482, -21.912378109428246,
               .00024927913909778, .045658874),
    ]
    node = SimpleNamespace(samples=rows, started='2026-12-24T08:53:16.609963+00:00')
    args = SimpleNamespace(odom=False, distance_m=None, turn_deg=None)
    assert measure.write_report(node, args) == 3
    report = json.loads(capsys.readouterr().out)
    assert report['metrics'] is None
    assert '2.610 м' in report['error']
    assert [Sample(**row) for row in report['samples']] == rows


def test_monitor_rejects_unsafe_status_and_even_zero_commands():
    node = Mock()
    observe = measure.Observer.observe
    observe(node, '/ap/status', Status(vehicle_type=1, mode=4))
    for change in (dict(armed=True), dict(flying=True), dict(mode=15),
                   dict(vehicle_type=2), dict(failsafe=[24])):
        with pytest.raises(RuntimeError, match='Disarm'):
            observe(node, '/ap/status', Status(**{**dict(vehicle_type=1, mode=4), **change}))
    for topic in ('/cmd_vel', '/ap/cmd_vel'):
        with pytest.raises(RuntimeError, match=topic):
            observe(node, topic, TwistStamped())


def test_dds_discovery_requires_confirmed_runtime():
    endpoint = SimpleNamespace(node_name='_NODE_NAME_UNKNOWN_', topic_type='geometry_msgs/msg/TwistStamped')
    assert not measure.runtime_present(0, [])
    assert not measure.runtime_present(0, [endpoint])
    endpoint.node_name = 'robocar_runtime'
    assert measure.runtime_present(0, [endpoint])
    with pytest.raises(RuntimeError):
        measure.runtime_present(1, [endpoint])
    with pytest.raises(RuntimeError):
        measure.runtime_present(0, [endpoint, endpoint])
    endpoint.node_name = 'other'
    with pytest.raises(RuntimeError):
        measure.runtime_present(0, [endpoint])


def test_ap_pair_skew_and_freshness(monkeypatch):
    monkeypatch.setattr(measure, 'time', SimpleNamespace(monotonic=lambda: 10.))
    node = Mock(odom=False, samples=[], pending={}, clock_ap=APClock())
    pose, twist = PoseStamped(), TwistStamped()
    node.now.return_value = 101_100_000_000
    node.clock_ap.observe(10**9, 101*10**9, 10.)
    pose.header.stamp.sec = twist.header.stamp.sec = 1
    pose.pose.orientation.w = 1.
    twist.header.stamp.nanosec = 50_000_001
    measure.Observer.pair(node, '/ap/pose/filtered', pose)
    measure.Observer.pair(node, '/ap/twist/filtered', twist)
    assert not node.samples
    twist.header.stamp.nanosec = 40_000_000
    node.now.return_value += 10**9
    with pytest.raises(ValueError, match='age'):
        measure.Observer.pair(node, '/ap/twist/filtered', twist)
    node.now.return_value -= 10**9
    measure.Observer.pair(node, '/ap/twist/filtered', twist)
    assert node.samples[0].age_s == pytest.approx(.1)
    assert not node.pending


def test_match_odom_tf_by_stamp_and_pose():
    odom, tf = Odometry(), TransformStamped()
    node = Mock(odom=True, samples=[], pending={})
    node.now.return_value = 1_100_000_000
    odom.header.stamp.sec = 1
    odom.pose.pose.orientation.w = tf.transform.rotation.w = 1.
    measure.Observer.pair(node, '/tf', tf)
    measure.Observer.pair(node, '/odom', odom)
    assert not node.samples
    tf.header.stamp.sec = 1
    tf.transform.translation.x = .02
    with pytest.raises(ValueError, match='TF'):
        measure.Observer.pair(node, '/tf', tf)
    tf.transform.translation.x = 0.
    measure.Observer.pair(node, '/tf', tf)
    assert len(node.samples) == 1
