"""Short-lived lidar landmarks and footprint checks in base_footprint (m, rad)."""
from dataclasses import dataclass
from itertools import combinations
import math

import numpy as np

from motion_control.kinematics import normalize_angle


def relative(pose, origin):
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return c*dx + s*dy, c*dy - s*dx, normalize_angle(pose[2] - origin[2])


def absolute(pose, origin):
    x, y, yaw = pose
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return origin[0] + c*x - s*y, origin[1] + s*x + c*y, normalize_angle(yaw + origin[2])


def blind_arc(angles, half_angle, increment):
    """Largest uncovered arc in the direction of travel, including sector edges."""
    if not len(angles):
        return 2*half_angle
    bearings = np.sort((angles + math.pi) % math.tau - math.pi)
    edges = np.clip(np.r_[bearings[-1]-math.tau, bearings, bearings[0]+math.tau],
                    -half_angle, half_angle)
    return max(0., float(np.max(np.diff(edges))) - abs(increment))


def scan_quality(scan, p, reverse=False):
    """Return reason, usable fraction and largest gap (rad).

    Coverage rules adapted from Eugen2255/autorace-team 97c1b6d, scan_guard.py
    and roadworks.py. Angles use the actual sensor mount in base_footprint.
    """
    d = np.asarray(scan.ranges, float)
    if (not len(d) or not math.isfinite(scan.angle_increment) or not scan.angle_increment
            or not math.isfinite(scan.angle_min) or not 0 < scan.range_min < scan.range_max):
        return 'geometry', 0., math.tau
    valid = ((d >= scan.range_min) & (d <= scan.range_max)) | np.isposinf(d)
    a = scan.angle_min + np.flatnonzero(valid)*scan.angle_increment + p['laser_yaw']
    half = math.radians(p.get('travel_half_angle_deg', 60.))
    gap = blind_arc(a, half, scan.angle_increment)
    if reverse:
        gap = max(gap, blind_arc(a-math.pi, half, scan.angle_increment))
    # C1 Standard can report several groups of positive sub-minimum ranges
    # per revolution. They remain missing in both coverage and scan_points.
    c1 = (p.get('filter_c1_outliers', False) and len(d) == 720
          and math.isclose(scan.range_min, .05, abs_tol=1e-7)
          and .49 <= math.degrees(abs(scan.angle_increment)) <= .51)
    reason = ''
    if np.any(d <= 0) or (not c1 and np.any(d < scan.range_min)):
        reason = 'below_min'
    elif valid.mean() < p.get('min_usable_share', .25):
        reason = 'sparse'
    elif gap > math.radians(p.get('max_blind_deg', 55.)):
        reason = 'blind'
    return reason, float(valid.mean()), gap


def scan_points(scan, p):
    """Keep rays in angular order, joining the wrap at the front of the C1."""
    d = np.asarray(scan.ranges, float)
    if scan_quality(scan, p)[0]:
        return None
    a = scan.angle_min + np.arange(len(d))*scan.angle_increment + p['laser_yaw']
    valid = ((d >= scan.range_min) & (d <= scan.range_max)) | np.isposinf(d)
    keep = valid & (d < 2.)
    a, d = a[keep], d[keep]
    return np.column_stack((d*np.cos(a) + p['laser_x'], d*np.sin(a)))[
        np.argsort(np.arctan2(np.sin(a), np.cos(a)))]


def blocked(points, v, w, margin, *, lap=False, slalom=False):
    """Sweep all four corners, including the tail swinging out on a turn."""
    nearby = points[(abs(points[:, 0]) < .5) & (abs(points[:, 1]) < .45)]
    if not len(nearby):
        return False
    t = (np.array([0., .16, .32, .48, .65]) if lap else np.linspace(0., .85, 10))[:, None]
    c, s = np.cos(w*t), np.sin(w*t)
    dx = nearby[:, 0] - (v*s/w if abs(w) > 1e-6 else v*t)
    dy = nearby[:, 1] - (v*(1.-c)/w if abs(w) > 1e-6 else 0.)
    x, y = dx*c + dy*s, dy*c - dx*s
    if lap:
        # Dimensions relative to the axle from the team's measured outline.
        if slalom:
            tight = (x >= -.222) & (x <= .095) & (abs(y) <= .117)
            core = (x >= -.203) & (x <= .056) & (abs(y) <= .100)
            return bool(core.any() or (tight.sum(axis=1) >= 3).any())
        return bool(np.any((x >= -.235) & (x <= .095) & (abs(y) <= .130)))
    return bool(np.any((x >= -.213-margin) & (x <= .066+margin) & (abs(y) <= .11025+margin)))


def clusters(points):
    gaps = np.linalg.norm(np.diff(points, axis=0), axis=1) > .055
    for group in np.split(points, np.flatnonzero(gaps)+1):
        if len(group) >= 5 and .075 < np.linalg.norm(np.ptp(group, axis=0)) < .29:
            yield group


def block_pair(points, p):
    """Fit the first two front faces. The third may still be occluded."""
    pitch, lateral = p['block_pitch_m'], p['block_offset_m']
    faces = []
    for g in clusters(points):
        x, y = np.median(g, axis=0)
        if .18 < x < 1.4 and abs(y) < .67 and np.ptp(g[:, 1]) > .12:
            faces.append((float(x), float(y)))
    faces.sort()
    for x, y in faces:
        if x > .57:
            break
        for u, v in faces:
            if u-x < .25 or abs(y-v) < .16:
                continue
            side = 1 if y > v else -1
            yaw = math.atan2(v-y, u-x) + math.atan2(side*2*lateral, pitch)
            if abs(yaw) > .43 or abs(math.hypot(u-x, v-y)-math.hypot(pitch, 2*lateral)) > .055:
                continue
            centre = absolute((.0425-pitch/2, 0., 0.), ((x+u)/2, (y+v)/2, yaw))
            if abs(relative((0., 0., 0.), centre)[1]) < .13:
                return centre, side
    return None


@dataclass(frozen=True)
class BlockLayout:
    """Front X and inner Y towards each box's side, relative to the entry frame."""
    near: tuple
    inner: tuple


def measure_blocks(points, p):
    """Fit the alternating faces without assuming equal spacing or a map pose."""
    faces = []
    for group in clusters(points):
        centre = np.median(group, axis=0)
        if (.16 < centre[0] < 1.9 and abs(centre[1]) < .68
                and .055 < np.ptp(group[:, 1]) < .25):
            faces.append((centre, group))
    faces.sort(key=lambda face: face[0][0])
    for (a, first), (b, second), (c, third) in combinations(faces, 3):
        if a[0] > .60:
            break
        if b[0]-a[0] < .15 or c[0]-b[0] < .15:
            continue
        groups = first, second, third
        # First and last stand on the same side. Their baseline gives the
        # direction of the straight, even while coming out of the zigzag.
        yaw = math.atan2(c[1]-a[1], c[0]-a[0])
        if abs(yaw) > .43:
            continue
        forward = np.array([math.cos(yaw), math.sin(yaw)])
        left = np.array([-forward[1], forward[0]])
        separation = (a-b) @ left
        mid = (a+b) @ left / 2
        if not .30 < abs(separation) < .48 or abs(mid) > .12:
            continue
        side = 1 if separation > 0 else -1
        # Near face and inner edge percentiles: autorace-team 97c1b6d,
        # roadworks.seen_blocks. Reject thin clutter and oblique side walls.
        if any(np.ptp(g @ forward) > .075 for g in groups):
            continue
        near = np.array([np.percentile(g @ forward, 20) for g in groups])
        if not np.all((np.diff(near) >= p['block_gap_min_m']) &
                      (np.diff(near) <= p['block_gap_max_m'])):
            continue
        inner = tuple(np.percentile(sign*(g @ left-mid), 5)
                      for g, sign in zip(groups, (side, -side, side)))
        if not all(.035 < edge < .205 for edge in inner):
            continue
        x, y = near[0]*forward + mid*left
        return (x, y, yaw), side, BlockLayout(tuple(near-near[0]), inner)
    return None


def update_blocks(points, pose, origin, side, layout):
    """Follow only still-visible front faces; avoid fitting the side of a passed box."""
    x, y, yaw = relative(pose, origin)
    c, s = math.cos(yaw), math.sin(yaw)
    u = x + c*points[:, 0] - s*points[:, 1]
    v = y + s*points[:, 0] + c*points[:, 1]
    near, inner = list(layout.near), list(layout.inner)
    for i, face in enumerate(near):
        if face-x <= .20:
            continue
        across = side*(-1)**i*v
        # A small yaw error can put the far inner corner across the estimated
        # centre line. Keep the face association by longitudinal position.
        mask = (abs(u-face) < .08) & (across > -.04) & (across < .34)
        if mask.sum() < 7 or np.ptp(across[mask]) < .115:
            continue
        edge = np.percentile(across[mask], 5)
        if edge < .205 and abs(edge-inner[i]) < .15:
            near[i] += .2*(np.percentile(u[mask], 20)-face)
            inner[i] += .2*(edge-inner[i])
    if abs(near[0]) > .08 or min(np.diff(near)) < .25:
        return layout
    return BlockLayout(tuple(near), tuple(inner))


def measured_slalom(x, y, yaw, side, layout, p):
    """Quintic shifts adapted from autorace-team 97c1b6d, SeenSlalom and steering."""
    target = slope = second = previous = 0.
    start = -p['block_entry_m']
    for i, (face, edge) in enumerate(zip(layout.near, layout.inner)):
        offset = -side*(-1)**i * p['gap_share']*(p['half_lane_m']-edge)/2
        length = face + .14 - start
        t = min(1., max(0., (x-start)/length))
        gain = offset - previous
        target += gain*t**3*(10 - 15*t + 6*t*t)
        slope += gain*30*t*t*(1-t)**2/length
        second += gain*60*t*(1-t)*(1-2*t)/length**2
        previous, start = offset, face + p['block_depth_m'] - .10
    speed = p['roadworks_speed']
    rate = speed*second/(1+slope*slope)**1.5 + 2.4*(math.atan(slope)-yaw) + 5*(target-y)
    return speed, max(-p['max_yaw_rate'], min(p['max_yaw_rate'], rate))


def refine(points, pose, origin, side, p):
    """Re-register visible inner corners to limit yaw drift between boxes."""
    x, y, yaw = relative(pose, origin)
    c, s = math.cos(yaw), math.sin(yaw)
    u = x + c*points[:, 0]-s*points[:, 1]
    v = y + s*points[:, 0]+c*points[:, 1]
    matches = []
    for i in range(3):
        ahead = i*p['block_pitch_m']-x
        sign = side*(-1)**i
        mask = (abs(u-x-ahead) < .105) & (abs(v-sign*p['block_offset_m']) < .155)
        if mask.sum() < 7 or ahead < -.28:
            continue
        edge = np.percentile(sign*v[mask], 4)
        dy = sign*(edge+.09-p['block_offset_m'])
        if abs(dy) < .06:
            matches.append((ahead, dy))
    if not matches:
        return origin
    slope = 0.
    if len(matches) > 1:
        (a, b), (d, e) = matches[0], matches[-1]
        slope = (e-b)/(d-a)
    dx, dy = matches[0]
    delta = np.clip(.17*slope, -.007, .007)
    # Rotate about the nearest observed box.
    return absolute((0., .18*dy-(x+dx)*delta, delta), origin)


def slalom(pose, origin, side, p, layout=None):
    """Use measured gaps when available, otherwise follow the nominal cosine."""
    x, y, yaw = relative(pose, origin)
    if layout is not None:
        return measured_slalom(x, y, yaw, side, layout, p)
    k = math.pi / p['block_pitch_m']
    a = -side * p['slalom_m']
    if x < 0:
        a *= .5
    phase = max(-math.pi, min(k*x, 2*math.pi))
    target = a*math.cos(phase)
    slope = -a*k*math.sin(phase)
    curvature = -k*k*target/(1+slope*slope)**1.5
    if x < 0:
        target += a
    if x < -p['block_pitch_m'] or x > 2*p['block_pitch_m']:
        curvature = 0.
    demand = curvature + 28*(target-y) + 7*normalize_angle(math.atan(slope)-yaw)
    speed = min(p.get('roadworks_speed', p['speed']), p['max_yaw_rate']/max(.01, abs(demand)))
    return speed, demand*speed
