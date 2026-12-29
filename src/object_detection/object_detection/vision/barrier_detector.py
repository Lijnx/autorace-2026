"""OpenCV-based barrier state detector."""
import math
from itertools import combinations

import cv2
import numpy as np


class BarrierDetector:
    """Detects an open or closed barrier using red stripe geometry."""

    CLASS_IDS = {
        'barrier_open': 5,
        'barrier_closed': 6,
    }

    RED_RANGES = (
        (
            np.array([0, 80, 60]),
            np.array([10, 255, 255]),
        ),
        (
            np.array([170, 80, 60]),
            np.array([180, 255, 255]),
        ),
    )

    REFERENCE_WIDTH = 1600
    REFERENCE_MIN_AREA = 40
    MIN_ASPECT_RATIO = 3.0

    def detect(self, image):
        """
        Return barrier detection or None.

        Result contains:
            state, class_id, confidence, angle,
            contour_count, bbox.
        """
        if image is None or image.size == 0:
            return None

        height, width = image.shape[:2]

        scale = width / self.REFERENCE_WIDTH
        min_area = self.REFERENCE_MIN_AREA * scale ** 2

        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        mask = np.zeros((height, width), dtype=np.uint8)

        for lower, upper in self.RED_RANGES:
            mask |= cv2.inRange(hsv, lower, upper)

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )

        stripes = []
        for contour in contours:
            if cv2.contourArea(contour) < min_area:
                continue

            (x, y), (a, b), angle = cv2.minAreaRect(contour)
            if not (.20*width < x <= width-1 and 0 <= y < .62*height and min(a, b) > 0):
                continue
            # A stripe clipped at the top or right can look shorter.
            if max(a, b) < 2.4*min(a, b):
                continue
            angle = (angle + 90*(a < b) + 60) % 180 - 60
            stripes.append((x, y, max(a, b), min(a, b), angle, contour))

        # Determine flag orientation from the row of stripe centres. The
        # diagonal print itself varies with perspective and gate installation.
        stripes.sort(key=lambda s: s[2]*s[3], reverse=True)
        closed_candidates, open_candidates = self._flags(stripes[:24], hsv)
        if not open_candidates and not closed_candidates:
            # On the rover the flag may leave the frame completely. Its
            # remaining stripes and the raised shaft are independent evidence.
            open_candidates = self._raised_boom(hsv, mask) or self._cropped_stripes(hsv)
        if bool(closed_candidates) == bool(open_candidates):
            return None

        if open_candidates:
            state = 'barrier_open'
            candidates = open_candidates
        else:
            state = 'barrier_closed'
            candidates = closed_candidates

        angles = [angle for angle, _ in candidates]
        median_angle = float(np.median(angles))

        selected_contours = [
            contour for _, contour in candidates
        ]

        points = np.concatenate(selected_contours)

        x, y, bbox_width, bbox_height = cv2.boundingRect(points)

        # Heuristic score based on the number of supporting segments.
        confidence = min(
            0.5 + 0.08 * len(candidates),
            0.90,
        )

        return {
            'state': state,
            'class_id': self.CLASS_IDS[state],
            'confidence': confidence,
            'angle': median_angle,
            'contour_count': len(candidates),
            'bbox': (
                x,
                y,
                x + bbox_width,
                y + bbox_height,
            ),
        }

    @classmethod
    def _flags(cls, stripes, hsv):
        """Find complete flags by the arrangement of three stripe centres."""
        height, width = hsv.shape[:2]
        closed, opened = [], []
        neighbours = [[] for _ in stripes]
        for i, j in combinations(range(len(stripes)), 2):
            x, y, length, _, angle, _ = stripes[i]
            u, v, size, _, other, _ = stripes[j]
            dx, dy = u-x, v-y
            step = math.hypot(dx, dy)
            if (not .55 < size/length < 1.8 or not .28*min(length, size) < step < .85*max(length, size)
                    or abs((other-angle+90) % 180-90) > 15):
                continue
            # Neighbours must be across the stripes, with white between them.
            direction = math.degrees(math.atan2(dy, dx))
            if abs((direction-angle) % 180-90) > 45:
                continue
            xs, ys = np.rint(np.linspace([x, y], [u, v], 19)).astype(int).T
            _, s, val = hsv[ys, xs].T
            if np.count_nonzero((s < 85) & (val > 110)) < 3:
                continue
            neighbours[i].append(j)
            neighbours[j].append(i)

        for i, adjacent in enumerate(neighbours):
            x, y = stripes[i][:2]
            for j, k in combinations(adjacent, 2):
                a, b = stripes[j][:2]
                c, d = stripes[k][:2]
                dx, dy = c-a, d-b
                offset = math.hypot(x-(a+c)/2, y-(b+d)/2)
                span = math.hypot(dx, dy)
                group = [stripes[n] for n in (j, i, k)]
                # A partially obscured stripe can be wider. Be more tolerant
                # when detecting a lowered flag than when authorizing motion.
                if (abs(dx) < .6*abs(dy) and max(a, x, c) < .70*width
                        and offset < .18*span):
                    closed = [s[4:] for s in group]
                elif (abs(dy) < .10*abs(dx) and min(a, x, c) > .50*width
                      and max(b, y, d) < .35*height and offset < .10*span
                      and all(s[2]/s[3] >= cls.MIN_ASPECT_RATIO for s in group)):
                    opened = [s[4:] for s in group]
        return closed, opened

    @staticmethod
    def _cropped_stripes(hsv):
        """Red neighbours separated by white, adapted from autorace-team
        97c1b6d, gate_finish.flag_stripes. Only inspect the top right corner.
        """
        h, w = hsv.shape[:2]
        left = int(.56*w)
        roi = hsv[:int(.24*h), left:]
        red = cv2.inRange(roi, (0, 95, 90), (10, 255, 255))
        red |= cv2.inRange(roi, (165, 95, 90), (179, 255, 255))
        red = cv2.morphologyEx(red, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        _, labels, stats, centres = cv2.connectedComponentsWithStats(red)
        area = stats[:, cv2.CC_STAT_AREA]
        scale = h*w/(640*480)
        spots = 1 + np.argsort(-area[1:])[:24]
        for i, j in combinations(spots[area[spots] >= 45*scale], 2):
            # The upper image boundary truncates the print, so its visible
            # length does not predict the size of the next stripe (boot 149).
            if (min(stats[i, 1], stats[j, 1]) > 1 or area[j] < .3*area[i]
                    or area[i]+area[j] < 180*scale):
                continue
            dx, dy = centres[j]-centres[i]
            # A vertical stack is consistent with the lowered flag, even
            # if it enters at the very top of the image on a bend (boot 141).
            if abs(dx) < .6*abs(dy) or math.hypot(dx, dy) > 1.6*stats[[i, j], 2:4].max():
                continue
            x, y = np.rint(np.linspace(centres[i], centres[j], 21)).astype(int).T
            ids = labels[y, x]
            gap = (ids != i) & (ids != j)
            if gap.sum() < 4 or gap.all() or ids[gap].any():
                continue
            _, sat, val = roi[y, x].T
            white = (sat[gap] <= 70) & (val[gap] >= .8*val[~gap].mean())
            if white.mean() >= .6:
                result = []
                for k in (i, j):
                    rows, cols = np.nonzero(labels == k)
                    points = np.column_stack((cols+left, rows)).astype(np.int32)
                    _, (a, b), angle = cv2.minAreaRect(points)
                    result.append(((angle+90*(a < b)) % 180, points.reshape(-1, 1, 2)))
                return result
        return []

    @staticmethod
    def _raised_boom(hsv, red):
        height, width = red.shape
        scale = width / 640
        # Three small red decals, equally spaced on a white boom. Their
        # centres give its angle even if the decals themselves are skewed.
        mask = red & ((hsv[:, :, 1] >= 110) & (hsv[:, :, 2] >= 110)).astype('uint8')
        marks = []
        for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            (x, y), size, _ = cv2.minAreaRect(contour)
            if (.58*width < x < width and .18*height < y < .60*height
                    and 20*scale**2 < cv2.contourArea(contour) < 125*scale**2
                    and 7*scale < max(size) < 23*scale):
                marks.append((x, y, contour))
        if not 3 <= len(marks) <= 40:
            return []

        def white(x, y):
            _, s, v = hsv[round(y), round(x)]
            return s < 80 and v >= 135

        for x, y, upper in marks:
            for u, v, lower in marks:
                dx, dy = (u-x)/2, (v-y)/2
                angle = np.degrees(np.arctan2(dy, dx))
                step = math.hypot(dx, dy)
                if not (45 <= angle <= 105 and 12*scale < step < 34*scale):
                    continue
                middle = next((c for a, b, c in marks
                               if np.hypot(a-x-dx, b-y-dy) < 3*scale), None)
                if middle is None or not all(white(x+k*dx, y+k*dy) for k in (.5, 1.5)):
                    continue
                return [(angle, s) for s in (upper, middle, lower)]
        return []

    def annotate(self, image, detection):
        """Draw the detected barrier and its state."""
        annotated = image.copy()

        if detection is None:
            return annotated

        x1, y1, x2, y2 = detection['bbox']

        cv2.rectangle(
            annotated,
            (x1, y1),
            (x2, y2),
            (0, 255, 0),
            2,
        )

        label = (
            f"{detection['state']} "
            f"{detection['angle']:.1f} deg"
        )

        cv2.putText(
            annotated,
            label,
            (x1, max(20, y1 - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2,
        )

        return annotated
