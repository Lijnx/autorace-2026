"""Hybrid backend combining YOLO and classical OpenCV detectors."""

import time

import cv2

from object_detection.backends.opencv_backend import OpenCVBackend


PARKING_CLASSES = {
    'parking_free',
    'parking_occupied',
}


class HybridBackend:
    """Combine YOLO parking detection with OpenCV traffic and barrier detection."""

    def __init__(self, yolo_backend):
        self.yolo_backend = yolo_backend
        self.opencv_backend = OpenCVBackend()

    def predict(self, image):
        start = time.perf_counter()

        # YOLO detects parking spaces.
        yolo_detections, yolo_annotated, _ = (
            self.yolo_backend.predict(image)
        )

        parking_detections = [
            detection
            for detection in yolo_detections
            if detection['class_name'] in PARKING_CLASSES
        ]

        # OpenCV detects traffic lights and barriers.
        opencv_detections, _, _ = (
            self.opencv_backend.predict(image)
        )

        detections = parking_detections + opencv_detections

        # Draw OpenCV detections on top of YOLO visualization.
        annotated = yolo_annotated.copy()

        for detection in opencv_detections:
            x1 = int(round(detection['x1']))
            y1 = int(round(detection['y1']))
            x2 = int(round(detection['x2']))
            y2 = int(round(detection['y2']))

            label = (
                f"{detection['class_name']} "
                f"{detection['confidence']:.2f}"
            )

            cv2.rectangle(
                annotated,
                (x1, y1),
                (x2, y2),
                (0, 255, 0),
                2,
            )

            cv2.putText(
                annotated,
                label,
                (x1, max(20, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2,
            )

        inference_time = time.perf_counter() - start

        return detections, annotated, inference_time
