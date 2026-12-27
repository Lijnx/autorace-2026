"""Bench interlocks. The instructor's runtime has its own independent watchdog."""
import math

import numpy as np
from robocar_lane.control import front_range


def profile_errors(values, profile, domain):
    problems = []
    for key, expected in {**profile, 'DDS_DOMAIN_ID': domain}.items():
        actual = values.get(key)
        if not isinstance(actual, (float, int)) or not math.isclose(actual, expected, rel_tol=1e-5):
            problems.append(f'{key}={actual}, нужно {expected}')
    return problems


def valid_limits(p, *, on_stand=False):
    return (0 < p['speed_m_s'] <= 0.10 and 0 < p['duration_s'] <= 1.0
            and 0 < p['odom_timeout_s'] <= 0.5 and 0 < p['scan_timeout_s'] <= 0.5
            and math.isfinite(p['laser_yaw_rad']) and 0.6 <= p['front_half_angle_rad'] <= math.pi
            and (on_stand or 0.6 <= p['clearance_m'] < math.inf))


def age(now_ns, msg):
    stamp = msg.header.stamp
    return (now_ns - stamp.sec * 10**9 - stamp.nanosec) * 1e-9


def camera_error(now_ns, image, cfg):
    if image is None or not 0 <= age(now_ns, image) <= cfg['meter']['camera_timeout_s']:
        return 'stale_camera'
    if (image.header.frame_id != 'camera_optical_frame' or image.encoding not in ('bgr8', 'rgb8')
            or (image.width, image.height) != (640, 480) or image.step < image.width * 3
            or len(image.data) != image.step * image.height):
        return 'invalid_camera'
    return ''


def footprint_hit(scan, yaw):
    """Nearest hit in the footprint, relative to lidar (m, X forward, Y left)."""
    r = np.asarray(scan.ranges, dtype=float)
    if np.isneginf(r).any():
        return (0., 0.)  # REP-117: too close to locate
    valid = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
    a = scan.angle_min + yaw + np.flatnonzero(valid) * scan.angle_increment
    distances = r[valid]
    x, y = distances * np.cos(a), distances * np.sin(a)
    # Lidar at X=-0.130 m. Include rear corners and 5 cm around the body.
    body_x = x - 0.130
    hits = np.flatnonzero((body_x >= -0.263) & (body_x <= 0.116) & (np.abs(y) <= 0.16025))
    if not hits.size:
        return None
    i = hits[distances[hits].argmin()]
    return float(x[i]), float(y[i])


def footprint_blocked(scan, yaw):
    return footprint_hit(scan, yaw) is not None


def turn_clearance(scan, cfg):
    """Check the disk swept by both rear corners, including the lidar offset."""
    p = cfg['turn']
    ranges = np.asarray(scan.ranges, dtype=float)
    if np.isneginf(ranges).any():
        return 'turn_obstacle'
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    a = scan.angle_min + cfg['laser_yaw_rad'] + np.flatnonzero(valid)*scan.angle_increment
    r = ranges[valid]
    if np.any(np.hypot(p['laser_x_m'] + r*np.cos(a), r*np.sin(a)) <= p['sweep_radius_m']):
        return 'turn_obstacle'
    if len(np.unique(np.floor(np.mod(a, 2*math.pi)/(math.pi/2)))) < 4:
        return 'turn_scan_incomplete'
    return ''


def odom_error(now_ns, odom, p):
    if odom is None or not 0 <= age(now_ns, odom) <= p['odom_timeout_s']:
        return 'stale_odom'
    if odom.header.frame_id != 'odom' or odom.child_frame_id != 'base_footprint':
        return 'invalid_odom_frame'
    twist = odom.twist.twist
    if not all(math.isfinite(x) for x in (twist.linear.x, twist.linear.y, twist.angular.z)):
        return 'invalid_odom_velocity'
    return ''


def sensor_error(now_ns, scan, odom, p, *, on_stand=False, wheels_free=False, lap=False):
    if lap and (error := odom_error(now_ns, odom, p)):
        return error
    if scan is None or not 0 <= age(now_ns, scan) <= p['scan_timeout_s']:
        return 'stale_scan'
    if scan.header.frame_id != 'laser_frame':
        return 'invalid_scan_frame'
    # Only the dedicated raised-wheel pulse has no path to check.
    if not lap and not (on_stand and wheels_free):
        distance = front_range(scan, p['laser_yaw_rad'], p['front_half_angle_rad'])
        if distance is None or not math.isfinite(distance):
            return 'invalid_front_range'
        if (footprint_blocked(scan, p['laser_yaw_rad']) if on_stand
                else distance < p['clearance_m']):
            return 'obstacle'
    return '' if lap else odom_error(now_ns, odom, p)


def rover_error(status):
    if status.vehicle_type != 1 or status.failsafe:
        return 'Rover / failsafe'
    if not status.armed or not status.flying or status.mode != 15:
        return 'требуются Arm, разрешённые выходы и Guided'
    return ''
