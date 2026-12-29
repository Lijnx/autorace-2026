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
        closed_candidates, open_candidates, pairs = self._flags(stripes[:24], hsv)
        if not open_candidates and pairs:
            open_candidates = self._raised_boom(hsv, mask, pairs)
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
        """Find regular triples, plus high pairs that need boom confirmation."""
        height, width = hsv.shape[:2]
        scale = width / 640
        closed, opened, high = [], [], []
        neighbours = [[] for _ in stripes]
        for i, j in combinations(range(len(stripes)), 2):
            x, y, length, thickness, angle, _ = stripes[i]
            u, v, size, depth, other, _ = stripes[j]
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
            if (min(x, u) > .5*width and max(y, v) < .22*height
                    and 24*scale < min(length, size) and max(length, size) < 85*scale
                    and min(thickness, depth) > 4*scale):
                high.append((stripes[i], stripes[j]))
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
        return closed, opened, high

    @staticmethod
    def _raised_boom(hsv, red, pairs):
        height, width = red.shape
        scale = width / 640
        # Three small red decals, equally spaced on a white boom. Their
        # centres give its angle even if the decals themselves are skewed.
        mask = red & ((hsv[:, :, 1] >= 110) & (hsv[:, :, 2] >= 110)).astype('uint8')
        marks = []
        for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            (x, y), size, _ = cv2.minAreaRect(contour)
            if (.58*width < x < .97*width and .18*height < y < .60*height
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
                for first, second in pairs:
                    a, b = first[:2]
                    c, d = second[:2]
                    # The flag sits on the extension of the boom. Its stripe
                    # centres run across that axis, including near vertical lift.
                    if abs(((a+c)/2-x)*dy - ((b+d)/2-y)*dx) > 65*scale*step:
                        continue
                    if (max(b, d) < y-2*step
                            and abs((c-a)*dx+(d-b)*dy) < .35*math.hypot(c-a, d-b)*step):
                        return [(angle, s) for s in (upper, middle, lower, first[-1], second[-1])]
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
