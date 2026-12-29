"""Find a steering target in the ground plane, relative to the drive axle."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class Observation:
    yellow: np.ndarray
    white: np.ndarray
    road: np.ndarray
    target: tuple | None  # (column, row) in the top-down image
    error: float | None  # metres, positive to the robot's left


class LaneDetector:
    # Resolution of our local top-down view, independent of the camera resolution.
    SCALE = 200  # pixels / metre

    def __init__(self, k, distortion, params):
        self.p = params
        self.k = np.asarray(k, float).reshape(3, 3)
        self.distortion = np.asarray(distortion, float)
        # Ground ROI: X forward from drive axle, Y left. Project to raw pixels
        # once, including lens distortion; never warp the whole camera frame.
        near, far, side = params['roi_m']
        self.origin = np.rint([side * self.SCALE, far * self.SCALE]).astype(int)
        rows, cols = round((far - near) * self.SCALE), 2 * self.origin[0] + 1
        v, u = np.indices((rows, cols), dtype=np.float32)
        cx, cy, height = params['camera_xyz']
        x = (self.origin[1] - v) / self.SCALE - cx
        y = (self.origin[0] - u) / self.SCALE - cy
        pitch = params['camera_pitch']
        c, s = math.cos(pitch), math.sin(pitch)
        optical = np.stack((-y, height * c - x * s, x * c + height * s), axis=-1)
        uv, _ = cv2.projectPoints(optical.reshape(-1, 3), np.zeros(3), np.zeros(3),
                                   self.k, self.distortion)
        self.map = uv.reshape(rows, cols, 2).astype(np.float32)
        outline = np.concatenate((self.map[0], self.map[:, -1],
                                  self.map[-1, ::-1], self.map[::-1, 0]))
        self.outline = np.rint(outline).astype(np.int32)

        # Candidates on an arc: heading is unknown, lookahead distance is fixed.
        radius = params['lookahead_m'] * self.SCALE
        angles = np.linspace(-0.9, 0.9, 121)
        self.cols = np.rint(self.origin[0] - radius * np.sin(angles)).astype(int)
        self.rows = np.rint(self.origin[1] - radius * np.cos(angles)).astype(int)
        if (min(self.rows) < 0 or max(self.rows) >= rows
                or min(self.cols) < 0 or max(self.cols) >= cols):
            raise ValueError('lookahead arc must fit inside roi_m')

    def _boundary(self, hsv, color, finish=False, least=0):
        hue, saturation, value = self.p[color + '_low']
        mask = cv2.inRange(hsv, (hue, saturation, max(value, least)), tuple(self.p[color + '_high']))
        if finish and color == 'white' and self.p.get('finish_white_range_m'):
            # On the last bend a distant reflection can join the outer tape.
            # Separate them before labelling; leave the full road for the finish.
            far = round(self.p['finish_white_range_m'] * self.SCALE)
            mask[:max(0, self.origin[1] - far)] = 0
        # Remove transverse braking stripes and speed bumps before fitting the
        # longitudinal tapes. A tape is only 30 mm wide in the ground plane.
        wide = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((1, 27), np.uint8))
        mask = cv2.subtract(mask, wide)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        accepted = np.zeros(count, dtype=np.uint8)
        if finish and color == 'white':
            # Checkerboard squares touch diagonally after projection. A tape
            # retains a continuous core after shaving 5 mm off each edge.
            core = cv2.erode(mask, np.ones((3, 3), np.uint8))
            _, parts, sizes, _ = cv2.connectedComponentsWithStats(core)
            continuous = np.unique(labels[(parts > 0) & (sizes[parts, 3] >= 20)])
        for i in range(1, count):
            _, top, _, length, area = stats[i]
            if finish and color == 'white' and i not in continuous:
                continue
            if (length >= self.p['min_tape_m'] * self.SCALE
                    and top + length >= self.origin[1] - 100 and area >= 45):
                accepted[i] = 255
        return accepted[labels]

    def _single_white(self, labels, stats, white):
        """Ignore left-hand fixings only with a continuous right edge in view."""
        # Side, width and reach from autorace-team 97c1b6d follow_visible_tape.
        # Keep the actual curve for our arc search instead of fitting a line.
        u, v = self.origin
        scale = self.SCALE
        rows = np.arange(len(white))
        ahead = (v - rows) / scale
        left_only = stats[:, 0] + stats[:, 2] <= u - .10 * scale
        left_only[0] = False
        if not left_only.any():
            return white
        for i in range(1, len(stats)):
            if left_only[i]:
                continue
            part = labels == i
            width = part.sum(axis=1)
            right = (part.argmax(axis=1) - u) / scale
            valid = ((ahead >= .19) & (ahead <= .66) & (right > .10) & (right < .50)
                     & (width >= 2) & (width < .09 * scale))
            edges = np.flatnonzero(np.diff(valid, prepend=False, append=False))
            for start, end in edges.reshape(-1, 2):
                if (end - start >= .115 * scale
                        and ahead[end-1] - .04 <= self.p['lookahead_m'] <= ahead[start] + .04):
                    return np.where(left_only[labels], 0, white)
        return white

    def _paired_white(self, yellow, white):
        """Resolve competing white marks using the width between inner edges."""
        bounds = self.p.get('paired_lane_width_m')
        if not bounds or not white.any():
            return white
        count, labels, stats, _ = cv2.connectedComponentsWithStats(white)
        if count <= 2:  # background and a single white tape
            return white
        if not yellow.any():
            return self._single_white(labels, stats, white)
        # Width criterion from Eugen2255/autorace-team 97c1b6d, track_paired_tapes.
        # Work in our ground projection. Keep the whole supported component,
        # including the near part where the inner bend leaves the camera view.
        lo, hi = np.asarray(bounds) * self.SCALE
        left = yellow.shape[1] - 1 - np.argmax(yellow[:, ::-1], axis=1)
        visible = yellow.any(axis=1)
        paired = np.zeros(count, dtype=bool)
        for i in range(1, count):
            part = labels == i
            width = part.argmax(axis=1) - left
            support = visible & part.any(axis=1) & (lo <= width) & (width <= hi)
            paired[i] = support.sum() >= self.p['pair_overlap_m'] * self.SCALE
        return np.where(paired[labels], white, 0) if paired.any() else white

    def detect(self, bgr, *, finish=False, start=False):
        road = cv2.remap(bgr, self.map, None, cv2.INTER_NEAREST)
        hsv = cv2.cvtColor(road, cv2.COLOR_BGR2HSV)
        share = self.p.get('tape_brightness_share', 0.)
        least = int(share * np.percentile(hsv[::2, ::4, 2], 95)) if share else 0
        yellow = self._boundary(hsv, 'yellow', least=least)
        if start:
            # A reflection on the green acceleration mat can run alongside
            # the yellow tape. Avoid changing thresholds on the rest of the lap.
            least = max(least, self.p.get('start_white_min', 0))
        white = self._boundary(hsv, 'white', finish, least)
        if not start and not finish:
            white = self._paired_white(yellow, white)
        result = Observation(yellow, white, road, None, None)
        return self.select_target(result)

    def select_target(self, result):
        """Recompute the target after filtering the ground-plane masks."""
        yellow, white = result.yellow, result.white
        result.error = result.target = None
        if not (yellow.any() or white.any()):
            return result

        def distance(mask):
            field = cv2.distanceTransform(cv2.bitwise_not(mask), cv2.DIST_L2, 5)
            return field[self.rows, self.cols] / self.SCALE

        left, right = distance(yellow), distance(white)
        # Equidistance works on tight bends where horizontal scan lines do not.
        # With one visible tape, use the expected distance to its inner edge.
        half = self.p['half_lane_m']
        error = (self.origin[0] - self.cols) / self.SCALE
        score = np.abs(np.minimum(left, half) - np.minimum(right, half))
        score += 0.04 * np.abs(error)
        closest = np.minimum(left, right)
        plausible = (closest > 0.16) & (closest < half + 0.06)
        score[~plausible] = np.inf
        best = int(np.argmin(score))
        if score[best] >= 0.065:
            return result

        # A distance alone cannot tell the inside of a bend from the outside.
        # Reject reversed colours and targets on the wrong side of a lone tape.
        u, v = int(self.cols[best]), int(self.rows[best])
        for mask, distances, side in [(yellow, left, -1), (white, right, 1)]:
            if distances[best] < half + 0.06:
                ys, xs = np.nonzero(mask)
                nearest = np.argmin((ys - v)**2 + (xs - u)**2)
                if (xs[nearest] - u) * side <= 0:
                    return result
        result.target = (u, v)
        result.error = float(error[best])
        return result

    def debug(self, bgr, result):
        """Raw image, accepted masks and target in one image for RViz or a bag."""
        overlay = bgr.copy()
        cv2.polylines(overlay, [self.outline], True, (255, 0, 180), 2)
        road = result.road.copy()
        for mask, color in [(result.yellow, (0, 130, 255)), (result.white, (255, 170, 0))]:
            road[mask > 0] = color
            pixels = np.rint(self.map[mask > 0]).astype(int)
            valid = ((pixels >= 0) & (pixels < (bgr.shape[1], bgr.shape[0]))).all(axis=1)
            overlay[pixels[valid, 1], pixels[valid, 0]] = color
        text = 'NO LANE'
        if result.target is not None:
            u, v = result.target
            cv2.circle(overlay, tuple(np.rint(self.map[v, u]).astype(int)), 7, (0, 255, 0), 2)
            cv2.line(road, tuple(self.origin), result.target, (0, 255, 0), 2)
            cv2.circle(road, result.target, 4, (0, 255, 0), -1)
            text = f'left error: {result.error:+.3f} m'
        cv2.putText(overlay, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 255), 2)
        top = cv2.hconcat([cv2.resize(img, (416, 312)) for img in (bgr, overlay)])
        masks = [cv2.cvtColor(m, cv2.COLOR_GRAY2BGR) for m in (result.yellow, result.white)]
        return cv2.vconcat([top, cv2.resize(cv2.hconcat([*masks, road]), (832, 160))])
