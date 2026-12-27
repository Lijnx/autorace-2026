"""Short-lived lidar landmarks and footprint checks in base_footprint (m, rad)."""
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


def _isolated_c1_returns(scan, d, short):
    """C1 Standard duplicates a sample across adjacent half-degree bins."""
    if (len(d) != 720 or not .0499 <= scan.range_min <= .0501
            or not .49 <= math.degrees(abs(scan.angle_increment)) <= .51
            or short.sum() > 6):
        return False
    # Treat a short group as missing, never replace it with a free-space ray.
    # Check across the wrap as well. A wider gap or nearby surface vetoes it.
    starts = np.flatnonzero(short & ~np.roll(short, 1))
    for start in starts:
        width = 1
        while short[(start+width) % len(d)]:
            width += 1
        if width > 3:
            return False
        left = d[(start - np.arange(1, 11)) % len(d)]
        right = d[(start + width + np.arange(10)) % len(d)]
        adjacent = np.r_[left[:4], right[:4]]
        if not np.all(np.isposinf(adjacent) | ((adjacent >= .35) & (adjacent <= scan.range_max))):
            return False
        context = np.r_[left, right]
        if not np.any(np.isfinite(context) & (context >= .35) & (context <= scan.range_max)):
            return False
    return True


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
    short = d < scan.range_min
    reason = ''
    if short.any() and not (p.get('filter_c1_outliers', False) and np.all(d[short] > 0)
                            and _isolated_c1_returns(scan, d, short)):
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


def slalom(pose, origin, side, p):
    """Track a cosine through alternate gaps. Slow down before saturating yaw."""
    x, y, yaw = relative(pose, origin)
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
