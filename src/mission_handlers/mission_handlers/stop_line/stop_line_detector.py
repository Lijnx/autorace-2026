"""Raw-image stop-line candidates for camera calibration and diagnostics."""

import cv2
import numpy as np


def detect_stop_line(image, stop_threshold=0.72):
    """
    Detect a white transverse stop line.

    Returns:
        None: no valid stop line found.
        dict: normalized bottom position and stop decision.
    """
    if image is None:
        return None

    height, width = image.shape[:2]

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(
        hsv,
        np.array([0, 0, 180]),
        np.array([180, 75, 255]),
    )

    kernel = cv2.getStructuringElement(
        cv2.MORPH_RECT,
        (5, 3),
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_OPEN,
        kernel,
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_CLOSE,
        kernel,
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )

    candidates = []

    for contour in contours:
        x, y, contour_width, contour_height = (
            cv2.boundingRect(contour)
        )

        ratio = contour_width / max(contour_height, 1)
        area = cv2.contourArea(contour)

        center_x = (x + contour_width / 2) / width
        bottom_y = (y + contour_height) / height

        valid = (
            contour_width > width * 0.12
            and ratio > 5
            and contour_height < height * 0.15
            and area > 100
            and 0.35 < center_x < 0.65
            and x > width * 0.02
            and x + contour_width < width * 0.98
            and bottom_y > 0.48
        )

        if valid:
            candidates.append(bottom_y)

    if not candidates:
        return None

    # Если найдено несколько кандидатов, выбираем ближайший.
    bottom_y = max(candidates)

    return {
        'bottom_y': float(bottom_y),
        'stop': bottom_y >= stop_threshold,
    }
