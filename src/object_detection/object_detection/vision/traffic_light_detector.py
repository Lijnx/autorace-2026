"""OpenCV-based green traffic light detector."""

import cv2
import numpy as np


class TrafficLightDetector:
    """Detects an active green traffic light."""

    CLASS_ID = 2
    CLASS_NAME = 'traffic_light_green'

    REFERENCE_WIDTH = 1600
    REFERENCE_HEIGHT = 1200

    # ROI around the traffic light.
    ROI = (470, 425, 545, 505)

    GREEN_LOWER = np.array([35, 60, 50])
    GREEN_UPPER = np.array([90, 255, 255])

    MIN_BRIGHTNESS = 100
    MIN_BRIGHT_GREEN_PIXELS = 5

    def detect(self, image):
        """
        Return green detection or None.

        Only a confirmed green signal produces a detection.
        """
        if image is None or image.size == 0:
            return None

        height, width = image.shape[:2]

        scale_x = width / self.REFERENCE_WIDTH
        scale_y = height / self.REFERENCE_HEIGHT

        x1, y1, x2, y2 = self.ROI

        x1 = round(x1 * scale_x)
        x2 = round(x2 * scale_x)
        y1 = round(y1 * scale_y)
        y2 = round(y2 * scale_y)

        x1 = max(0, min(x1, width))
        x2 = max(0, min(x2, width))
        y1 = max(0, min(y1, height))
        y2 = max(0, min(y2, height))

        if x1 >= x2 or y1 >= y2:
            return None

        crop = image[y1:y2, x1:x2]

        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)

        green_mask = cv2.inRange(
            hsv,
            self.GREEN_LOWER,
            self.GREEN_UPPER,
        )

        bright_mask = (
            (green_mask > 0)
            & (hsv[:, :, 2] > self.MIN_BRIGHTNESS)
        )

        bright_count = int(np.count_nonzero(bright_mask))

        if bright_count < self.MIN_BRIGHT_GREEN_PIXELS:
            return None

        # Provisional heuristic score, not a calibrated probability.
        confidence = min(
            0.95,
            0.5 + bright_count / 50.0,
        )

        return {
            'class_id': self.CLASS_ID,
            'class_name': self.CLASS_NAME,
            'confidence': confidence,
            'bright_green_pixels': bright_count,
            'x1': float(x1),
            'y1': float(y1),
            'x2': float(x2),
            'y2': float(y2),
        }

    def annotate(self, image, detection):
        """Draw the traffic light ROI and detection result."""
        annotated = image.copy()

        if detection is None:
            return annotated

        # OpenCV rectangle requires integer coordinates.
        x1 = int(round(detection['x1']))
        y1 = int(round(detection['y1']))
        x2 = int(round(detection['x2']))
        y2 = int(round(detection['y2']))

        cv2.rectangle(
            annotated,
            (x1, y1),
            (x2, y2),
            (0, 255, 0),
            2,
        )

        label = (
            f"GREEN "
            f"{detection['bright_green_pixels']} px"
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
