"""A disappearing flag is not an open gate."""
import numpy as np


def barrier_state(labels):
    opened = 'barrier_open' in labels
    closed = 'barrier_closed' in labels
    if opened == closed:
        return 'unknown'
    return 'open' if opened else 'closed'


def gate_corridor_clear(points, p):
    """Check from the nose through the flag zone on a validated base_footprint scan."""
    x, y = points.T
    return not np.any((x >= .066) & (x <= p['gate_clear_m']) & (abs(y) <= p['gate_half_width_m']))


class GateFlag:
    """Track the lowered flag from rest, then look through its former bearings.

    Adapted from autorace-team 97c1b6d (observe_arm / way_is_free). Require
    simultaneous camera confirmation and actual returns beyond the gate.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.geometry = self.rays = None
        self.count = 0
        self.clear_since = None

    def observe(self, stamp, scan, p, closed, clear):
        geometry = len(scan.ranges), scan.angle_min, scan.angle_increment
        if self.geometry != geometry:
            self.reset()
            self.geometry = geometry
        if not clear:
            self.clear_since = None
        d = np.asarray(scan.ranges, float)
        a = scan.angle_min + np.arange(len(d))*scan.angle_increment + p['laser_yaw']
        valid = np.isfinite(d) & (d >= scan.range_min) & (d <= scan.range_max)
        d = np.where(valid, d, 0.)
        x = d*np.cos(a)+p['laser_x']
        if self.count < p['gate_flag_scans']:
            flag = (valid & (x >= p['gate_stop_m']) & (x <= p['gate_clear_m'])
                    & (abs(d*np.sin(a)) <= p['gate_half_width_m']))
            if self.rays is not None:
                flag &= self.rays
            # Neighbouring beams must hit the flag on every confirming scan.
            if not closed or not np.any(flag[1:] & flag[:-1]):
                self.reset()
                return
            self.rays = flag
            self.count += 1
        elif clear:
            # Missing rays (including +inf) cannot prove that the flag moved.
            beyond = self.rays & valid & (x > p['gate_clear_m'])
            if np.count_nonzero(beyond) < 2:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = stamp
