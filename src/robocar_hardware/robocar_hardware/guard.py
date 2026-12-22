"""Bench interlocks. The instructor's runtime has its own independent watchdog."""
import math

from robocar_lane.control import front_range


def profile_errors(values, profile, domain):
    problems = []
    for key, expected in {**profile, 'DDS_DOMAIN_ID': domain}.items():
        actual = values.get(key)
        if not isinstance(actual, (float, int)) or not math.isclose(actual, expected, rel_tol=1e-5):
            problems.append(f'{key}={actual}, нужно {expected}')
    return problems


def valid_limits(p):
    return (0 < p['speed_m_s'] <= 0.10 and 0 < p['duration_s'] <= 1.0
            and 0 < p['odom_timeout_s'] <= 0.5 and 0 < p['scan_timeout_s'] <= 0.5
            and math.isfinite(p['laser_yaw_rad']) and 0.6 <= p['front_half_angle_rad'] <= math.pi
            and 0.6 <= p['clearance_m'] < math.inf)


def age(now_ns, msg):
    stamp = msg.header.stamp
    return (now_ns - stamp.sec * 10**9 - stamp.nanosec) * 1e-9


def sensor_error(now_ns, scan, odom, p):
    if scan is None or not 0 <= age(now_ns, scan) <= p['scan_timeout_s']:
        return 'stale_scan'
    if scan.header.frame_id != 'laser_frame':
        return 'invalid_scan_frame'
    distance = front_range(scan, p['laser_yaw_rad'], p['front_half_angle_rad'])
    if distance is None or not math.isfinite(distance):
        return 'invalid_front_range'
    if distance < p['clearance_m']:
        return 'obstacle'
    if odom is None or not 0 <= age(now_ns, odom) <= p['odom_timeout_s']:
        return 'stale_odom'
    if odom.header.frame_id != 'odom' or odom.child_frame_id != 'base_footprint':
        return 'invalid_odom_frame'
    if not all(math.isfinite(x) for x in (odom.twist.twist.linear.x, odom.twist.twist.angular.z)):
        return 'invalid_odom_velocity'
    return ''


def rover_error(status):
    if status.vehicle_type != 1 or status.failsafe:
        return 'Rover / failsafe'
    if not status.armed or not status.flying or status.mode != 15:
        return 'требуются Arm, разрешённые выходы и Guided'
    return ''
