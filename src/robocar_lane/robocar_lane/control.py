"""ROS-independent steering and range checks."""
import math

import numpy as np


class Steering:
    def __init__(self, params):
        self.p = params
        self.reset()

    def reset(self):
        self.previous = None
        self.integral = 0.0
        self.derivative = 0.0

    def update(self, error, stamp):
        """One integration step per *image*, independent of command timer rate."""
        p = self.p
        dt = stamp - self.previous[0] if self.previous else 0.0
        if not 0 < dt <= p['camera_timeout']:
            self.reset()
            dt = 0.0
        else:
            rate = (error - self.previous[1]) / dt
            self.derivative += dt / (0.10 + dt) * (rate - self.derivative)
        self.previous = stamp, error
        base = p['kp'] * error + p['kd'] * self.derivative + p['trim']
        limit = p['max_yaw_rate']
        delta = p['ki'] * error * dt
        # Freeze the integrator if the increment would drive further into saturation.
        if abs(base + self.integral + delta) <= limit or (base + self.integral) * delta < 0:
            bound = p['integral_limit']
            self.integral = max(-bound, min(bound, self.integral + delta))
        return max(-limit, min(limit, base + self.integral))


def front_range(scan, yaw, half_angle):
    """Return nearest forward beam, +inf for free space, None for missing data."""
    ranges = np.asarray(scan.ranges, dtype=float)
    if (not ranges.size or not math.isfinite(scan.angle_increment) or not scan.angle_increment
            or not math.isfinite(scan.angle_min) or not 0 <= scan.range_min < scan.range_max):
        return None
    angles = scan.angle_min + yaw + np.arange(ranges.size) * scan.angle_increment
    sector = ranges[np.cos(angles) >= math.cos(half_angle)]
    if np.isneginf(sector).any():  # REP-117: too close to measure
        return 0.0
    valid = (sector >= scan.range_min) & (sector <= scan.range_max)
    if valid.any():
        return float(sector[valid].min())
    return math.inf if np.isposinf(sector).any() else None


def stop_reason(now, image_stamp, scan_stamp, error, distance, params, blocked=False):
    if image_stamp is None or not 0 <= now - image_stamp <= params['camera_timeout']:
        return 'stale_camera'
    if error is None or not math.isfinite(error):
        return 'lost_lane'
    if scan_stamp is None or not 0 <= now - scan_stamp <= params['scan_timeout']:
        return 'stale_scan'
    if distance is None or math.isnan(distance):
        return 'invalid_scan'
    if distance < params['clear_range' if blocked else 'stop_range']:
        return 'obstacle'
    return None
