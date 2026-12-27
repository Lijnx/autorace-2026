"""OpenCV-based barrier state detector."""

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
    MIN_CONTOURS = 3

    CLOSED_RANGE = (-35.0, 15.0)
    OPEN_RANGE = (60.0, 105.0)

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

        closed_candidates = []
        open_candidates = []

        for contour in contours:
            if cv2.contourArea(contour) < min_area:
                continue

            rect = cv2.minAreaRect(contour)
            (_, _), (rect_width, rect_height), angle = rect

            if min(rect_width, rect_height) == 0:
                continue

            aspect_ratio = (
                max(rect_width, rect_height)
                / min(rect_width, rect_height)
            )

            if aspect_ratio < self.MIN_ASPECT_RATIO:
                continue

            if rect_width < rect_height:
                angle += 90
            # minAreaRect may report -15 or 165 for the very same stripe.
            angle = (angle + 60) % 180 - 60
            x, y = rect[0]
            if y > .62 * height:
                continue

            if (self.CLOSED_RANGE[0] <= angle <= self.CLOSED_RANGE[1]
                    and .20 * width < x < .70 * width):
                closed_candidates.append((angle, contour))

            elif (self.OPEN_RANGE[0] <= angle <= self.OPEN_RANGE[1]
                  and .50 * width < x < .90 * width and y < .35 * height):
                open_candidates.append((angle, contour))

        closed_candidates = self._group(closed_candidates, hsv, False)
        open_candidates = self._group(open_candidates, hsv, True)
        closed_count = len(closed_candidates)
        open_count = len(open_candidates)

        if open_count < self.MIN_CONTOURS:
            # On the physical gate the raised flag can be clipped at the top.
            # Require both its remaining stripes AND the inclined boom.
            raised = self._cropped_flag(hsv, mask, contours)
            if raised:
                open_candidates = raised
                open_count = len(raised)

        if max(closed_count, open_count) < self.MIN_CONTOURS:
            return None

        if min(closed_count, open_count) >= self.MIN_CONTOURS:
            return None

        if open_count > closed_count:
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

    @staticmethod
    def _cropped_flag(hsv, red, contours):
        height, width = red.shape
        scale = width / 640
        # A pair of wide, slanted stripes crossing the top of the frame.
        flags = []
        for contour in contours:
            (x, y), (a, b), angle = cv2.minAreaRect(contour)
            if not (.5*width < x < .88*width and y < .09*height
                    and 24*scale < max(a, b) < 85*scale and 4*scale < min(a, b)
                    and max(a, b) > 2.4*min(a, b)):
                continue
            angle = (angle + 90*(a < b)) % 180
            if 18 <= angle <= 55:
                flags.append((x, y, angle, contour))
        if len(flags) < 2:
            return []
        # Three small red decals, equally spaced on a white boom. Their
        # centres give its angle even if the decals themselves are skewed.
        mask = red & ((hsv[:, :, 1] >= 110) & (hsv[:, :, 2] >= 110)).astype('uint8')
        marks = []
        for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            (x, y), size, _ = cv2.minAreaRect(contour)
            if (.58*width < x < .97*width and .18*height < y < .51*height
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
                if not (45 <= angle <= 78 and 12*scale < np.hypot(dx, dy) < 34*scale):
                    continue
                middle = next((c for a, b, c in marks
                               if np.hypot(a-x-dx, b-y-dy) < 3*scale), None)
                if middle is None or not all(white(x+k*dx, y+k*dy) for k in (.5, 1.5)):
                    continue
                for a, b, alpha, first in flags:
                    if abs((a-x)*dy - (b-y)*dx) > 65*scale*np.hypot(dx, dy):
                        continue
                    for c, d, beta, second in flags:
                        if (8*scale < b-d < 35*scale and 0 < c-a < 35*scale
                                and abs(alpha-beta) < 12 and white((a+c)/2, (b+d)/2)):
                            return [(angle, s) for s in (upper, middle, lower, first, second)]
        return []

    @staticmethod
    def _group(candidates, hsv, raised):
        """Find neighbouring red stripes with a white gap on one flag."""
        boxes = []
        for angle, contour in sorted(candidates, key=lambda a: cv2.contourArea(a[1]),
                                     reverse=True)[:24]:
            (x, y), size, _ = cv2.minAreaRect(contour)
            boxes.append((x, y, max(size), angle, contour))
        best = []
        for x, y, size, angle, contour in boxes:
            group = [(angle, contour)]
            for u, v, length, other, candidate in boxes:
                across, along = (v-y, u-x) if raised else (u-x, v-y)
                if (abs(across) > .55*size or not 1 < abs(along) < 2.5*size
                        or not .5 < length/size < 2 or abs(other-angle) > 18):
                    continue
                xs, ys = np.rint(np.linspace([x, y], [u, v], 19)).astype(int).T
                _, s, val = hsv[ys, xs].T
                if np.count_nonzero((s < 85) & (val > 110)) >= 3:
                    group.append((other, candidate))
            if len(group) > len(best):
                best = group
        return best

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
