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
    OPEN_RANGE = (60.0, 90.0)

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

            if self.CLOSED_RANGE[0] <= angle <= self.CLOSED_RANGE[1]:
                closed_candidates.append((angle, contour))

            elif self.OPEN_RANGE[0] <= angle <= self.OPEN_RANGE[1]:
                open_candidates.append((angle, contour))

        closed_count = len(closed_candidates)
        open_count = len(open_candidates)

        if max(closed_count, open_count) < self.MIN_CONTOURS:
            return None

        if closed_count == open_count:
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
