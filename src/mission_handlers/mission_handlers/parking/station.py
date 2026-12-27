"""Local parking frame and manoeuvre, metres and radians, X along the lane.

Adapted with permission from Eugen2255/autorace-team 97c1b6d,
autorace_lane/autorace_lane/parking.py. The frame here is measured on approach
instead of coming from a map; no world pose or referee data are required.
"""
from collections import deque
import math

import cv2
import numpy as np

from lidar_perception.roadworks import absolute, relative


def lane_axis(white, detector):
    """Fit the inner edge of the continuous right tape as the bend ends."""
    mid, far = detector.origin
    scale = detector.SCALE
    rows = np.arange(far-round(.74*scale), far-round(.26*scale))
    strip = white[rows, mid+round(.15*scale):]
    keep = strip.any(axis=1)
    if keep.sum() < .75*len(rows):
        return None
    x = (far-rows[keep])/scale
    y = -(np.argmax(strip[keep], axis=1)/scale+.15)
    slope, intercept = np.polyfit(x, y, 1)
    distance = -intercept/math.hypot(1., slope)
    if np.std(y-slope*x) > .012 or not .26 < distance < .43:
        return None
    return math.atan(slope), distance


def bay_edge(road, detector, pose):
    """First sustained blue patch inside the parking apron in station X."""
    mask = cv2.inRange(cv2.cvtColor(road, cv2.COLOR_BGR2HSV), (95, 95, 60), (125, 255, 255))
    rows, cols = np.nonzero(mask)
    x = (detector.origin[1]-rows)/detector.SCALE
    y = (detector.origin[0]-cols)/detector.SCALE
    c, s = math.cos(pose[2]), math.sin(pose[2])
    depth = pose[1]+s*x+c*y
    along = pose[0]+c*x-s*y
    hits = np.histogram(along[(depth > .5) & (depth < .66)], np.arange(.04, .51, .02))[0]
    # Each bin represents .02 x .16 m. Require three neighbours with >50% cover.
    good = hits > .5*.02*.16*detector.SCALE**2
    first = np.flatnonzero(good[:-2] & good[1:-1] & good[2:])
    return .04+.02*int(first[0]) if len(first) else None


def lidar_votes(points, pose, cells, depth):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    x, y = points.T
    along = pose[0]+c*x-s*y
    inside = abs(pose[1]+s*x+c*y-depth) <= .30
    return tuple(int(np.count_nonzero(inside & (abs(along-center) <= .20))) for center in cells)


def exclusive(votes, minimum, noise):
    for cell in (0, 1):
        if votes[cell] >= minimum and votes[1-cell] <= noise:
            return cell
    return None


def camera_occupied(bgr, detector, pose, cells, depth, white):
    """Project both marker windows through the actual calibrated camera."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (48, 95, 80), (94, 255, 255))
    if white:
        mask |= cv2.inRange(hsv, (0, 0, 200), (179, 40, 255))
    h, w = mask.shape
    cx, cy, height = detector.p['camera_xyz']
    pitch = detector.p['camera_pitch']
    c, s = math.cos(pitch), math.sin(pitch)
    votes = []
    for center in cells:
        x, y, _ = relative((center, depth, 0.), pose)
        x, y = x-cx, y-cy
        corners = np.array([[-y+dy, z*c-x*s, x*c+z*s]
                            for dy in (-.15, .15) for z in (height, height-.20)])
        if corners[:, 2].min() <= .05:
            return None
        uv, _ = cv2.projectPoints(corners, np.zeros(3), np.zeros(3), detector.k, detector.distortion)
        u, v, width, size = cv2.boundingRect(uv.astype(np.float32))
        if min(u, v) < 0 or u+width > w or v+size > h:
            return None
        stats = cv2.connectedComponentsWithStats(mask[v:v+size, u:u+width])[2][1:]
        upright = stats[stats[:, cv2.CC_STAT_HEIGHT] >= .5*size]
        votes.append(max(upright[:, cv2.CC_STAT_AREA], default=0))
    scale = h*w/(640*480)
    return exclusive(votes, max(8, 30*scale), max(2, 10*scale))


def settled(votes):
    return votes[0] if len(votes) == votes.maxlen and len(set(votes)) == 1 else None


class Parking:
    def __init__(self, p):
        self.p = p
        if not (0 < p['parking_after_m'] < p['parking_limit_m'] <= 3.5
                and .4 <= p['parking_survey_rad'] <= 1.
                and .3 <= p['parking_near_m'] <= .6 and .5 <= p['parking_pitch_m'] <= .6
                and .7 <= p['parking_marker_m'] <= .95 and .8 <= p['parking_depth_m'] <= .94
                and .04 <= p['parking_speed'] <= .10 and 2. <= p['parking_hold_s'] <= 10.
                and .5 <= p['parking_lidar_s'] < p['parking_select_s'] <= 15.
                and 0 < p['parking_gate_after_m'] < p['parking_gate_limit_m'] <= 4.):
            raise ValueError('Unsafe parking parameters')
        self.origin = self.cell = self.since = None
        self.near = p['parking_near_m']
        self.axes = deque(maxlen=3)
        self.edges = deque(maxlen=3)
        self.lidar = deque(maxlen=3)
        self.camera = deque(maxlen=3)
        self.source = None
        self.support = None
        self.imu_pose = self.last_odom = self.last_heading = None

    def update_heading(self, pose, heading):
        """Like the peer HeadingOdometry: rotate wheel steps by relative IMU yaw.

        Keep the initial odometry frame; the IMU's absolute heading is irrelevant.
        The hardware /odom already uses the Pixhawk estimator.
        """
        if self.imu_pose is None:
            self.imu_pose = pose
        else:
            dx, dy, da = relative(pose, self.last_odom)
            turn = math.remainder(heading-self.last_heading, math.tau)
            # Wheel displacement is at the midpoint of the wheel heading change.
            angle = .5*(turn-da)
            c, s = math.cos(angle), math.sin(angle)
            self.imu_pose = absolute((c*dx-s*dy, s*dx+c*dy, turn), self.imu_pose)
        self.last_odom, self.last_heading = pose, heading

    @property
    def cells(self):
        return self.near, self.near+self.p['parking_pitch_m']

    def reset_observations(self):
        for votes in (self.axes, self.edges, self.lidar, self.camera):
            votes.clear()
        self.since = None
        self.support = None

    def approach(self, pose, white, detector):
        axis = lane_axis(white, detector)
        if axis is None or not -.04 <= axis[0] <= .25:
            self.axes.clear()
            return
        angle, distance = axis
        correction = self.p['half_lane_m']-distance
        self.axes.append(absolute((-correction*math.sin(angle), correction*math.cos(angle), angle),
                                  pose))
        if len(self.axes) == 3 and all(abs(relative(a, self.axes[-1])[2]) < .08 for a in self.axes):
            self.origin = self.axes[-1]

    def image(self, pose, road, bgr, detector):
        local = relative(self.imu_pose or pose, self.origin)
        edge = bay_edge(road, detector, local)
        if edge is not None:
            self.edges.append(edge)
            if len(self.edges) == 3 and np.ptp(self.edges) <= .04:
                # The white border occupies the first centimetre of the bay.
                near = float(np.median(self.edges)) + .5*self.p['parking_pitch_m']-.01
                if abs(near-self.near) > .015:
                    self.lidar.clear()
                    self.camera.clear()
                    self.support = None
                self.near = near
        self.camera.append(camera_occupied(bgr, detector, local, self.cells,
                                          self.p['parking_marker_m'], self.p.get('require_red')))

    def scan(self, pose, points):
        local = relative(self.imu_pose or pose, self.origin)
        votes = lidar_votes(points, local, self.cells, self.p['parking_marker_m'])
        self.lidar.append(exclusive(votes, 5, 2))
        # While changing Hold -> Guided a narrow marker may lose a few rays.
        # Never acquire a bay on weak evidence, or retain it on an empty scan.
        if self.support != exclusive(votes, 3, 2):
            self.support = None

    def select(self, now):
        if self.source == 'skip':
            return True
        if self.since is None:
            self.since = now
        lidar, camera = settled(self.lidar), settled(self.camera)
        if self.support is not None:
            if all(v is None or v == self.support for v in self.camera):
                return True
            self.support = None
        self.cell = self.source = None
        # A conflicting camera observation vetoes a lidar-only decision. An
        # out-of-view marker on a narrow camera yields None, not a free bay.
        lidar_only = (now-self.since >= self.p['parking_lidar_s']
                      and all(v is None or v == lidar for v in self.camera))
        if lidar is not None and (camera == lidar or lidar_only):
            self.support = lidar
            self.cell = 1-lidar
            self.source = 'camera+lidar' if camera == lidar else 'lidar'
        elif now-self.since >= self.p['parking_select_s']:
            self.cell = None
            self.source = 'skip'
        else:
            return False
        return True

    def motion(self, phase, pose, lane_ready):
        """Return (next phase, v, w); collapse transitions without intermediate zeros."""
        x, y, yaw = relative(self.imu_pose or pose, self.origin)
        limit = self.p['max_yaw_rate']
        cell = self.cells[self.cell] if self.cell is not None else None
        speed = self.p['parking_speed']
        turns = {'park_survey': (self.p['parking_survey_rad'], 'park_select'),
                 'park_align': (0., 'park_approach' if cell is not None else 'park_return'),
                 'park_turn': (math.pi/2, 'park_enter'), 'park_exit': (0., 'park_return')}
        if phase in turns:
            heading, following = turns[phase]
            error = math.remainder(heading-yaw, math.tau)
            if abs(error) > .02:
                return phase, 0., math.copysign(min(limit, max(.15, 2*abs(error))), error)
            if following == 'park_select':
                return following, 0., 0.
            return self.motion(following, pose, lane_ready)
        if phase == 'park_approach':
            remaining, cross, heading, following = cell-x, -y, 0., 'park_turn'
        elif phase == 'park_enter':
            remaining, cross, heading, following = self.p['parking_depth_m']-y, x-cell, math.pi/2, 'park_hold'
        elif phase == 'park_reverse':
            remaining, cross, heading, following = y, x-cell, math.pi/2, 'park_exit'
        elif phase == 'park_return':
            remaining, cross, heading, following = self.cells[1]+.44-x, -y, 0., 'to_gate'
        else:
            raise ValueError(phase)
        if abs(cross) > .14 or abs(math.remainder(heading-yaw, math.tau)) > .55:
            return 'off_path', 0., 0.
        if remaining <= .006:
            if following == 'to_gate':
                return ('to_gate' if lane_ready else 'lost_lane'), 0., 0.
            if following == 'park_hold':
                return following, 0., 0.
            return self.motion(following, pose, lane_ready)
        direction = -1 if phase == 'park_reverse' else 1
        target = heading+direction*max(-.30, min(.30, 3.8*cross))
        v = direction*min(speed, max(.04, 1.8*remaining))
        w = max(-limit, min(limit, 2.5*math.remainder(target-yaw, math.tau)))
        return phase, v, w
