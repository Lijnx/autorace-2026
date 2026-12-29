"""Screen incoming images before lane and signal detection.

Adapted with permission from Eugen2255/autorace-team, 97c1b6d,
autorace_lane/autorace_lane/camera_guard.py. Keep the original byte-row
reduction and thresholds: they were measured together on track images.
"""
import cv2
import numpy as np


REDUCED_SIZE = 80, 60
EDGE_LEVELS = 10
MIN_EDGE_SHARE = .02


def edge_share(rows):
    small = cv2.resize(rows, REDUCED_SIZE, interpolation=cv2.INTER_AREA).astype(np.float32)
    across, down = (cv2.Sobel(small, cv2.CV_32F, dx, 1-dx) for dx in (1, 0))
    return float((cv2.magnitude(across, down) > 4*EDGE_LEVELS).mean())


def picture_fault(msg):
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(msg.encoding, 1)
    if (not msg.width or not msg.height or msg.step < channels*msg.width
            or len(msg.data) != msg.height*msg.step):
        return 'incomplete_frame'
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    return 'camera_covered' if edge_share(rows) < MIN_EDGE_SHARE else None
