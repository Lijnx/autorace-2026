"""OpenCV backend for traffic light and barrier detection."""

from time import perf_counter

from object_detection.vision.barrier_detector import BarrierDetector
from object_detection.vision.traffic_light_detector import StartLightDetector, TrafficLightDetector


class OpenCVBackend:
    """Combine barrier and traffic light detectors."""

    def __init__(self, *, physical_start=False, **kwargs):
        self.barrier_detector = BarrierDetector()
        self.traffic_light_detector = StartLightDetector() if physical_start else TrafficLightDetector()

    def predict(self, image):
        """
        Detect barrier and traffic light.

        Returns:
            detections: list of standard detection dictionaries.
            annotated_image: BGR image.
            inference_time: processing time in seconds.
        """
        start_time = perf_counter()

        detections = []
        annotated = image.copy()

        # Barrier detection
        barrier = self.barrier_detector.detect(image)

        if barrier is not None:
            x1, y1, x2, y2 = barrier['bbox']
            class_name = barrier['state']

            detections.append({
                'class_id': barrier['class_id'],
                'class_name': class_name,
                'confidence': barrier['confidence'],
                'x1': float(x1),
                'y1': float(y1),
                'x2': float(x2),
                'y2': float(y2),
            })

            annotated = self.barrier_detector.annotate(
                annotated,
                barrier,
            )

        # Traffic light detection
        traffic_light = self.traffic_light_detector.detect(image)

        if traffic_light is not None:
            detections.append(traffic_light)

            annotated = self.traffic_light_detector.annotate(
                annotated,
                traffic_light,
            )

        inference_time = perf_counter() - start_time

        return detections, annotated, inference_time
