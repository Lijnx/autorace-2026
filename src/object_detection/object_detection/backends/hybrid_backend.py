"""YOLO red/yellow with small-lamp fallback; OpenCV green and gate states."""
from time import perf_counter

import cv2

from .opencv_backend import OpenCVBackend


class HybridBackend:
    def __init__(self, yolo_backend):
        self.yolo_backend = yolo_backend
        self.opencv_backend = OpenCVBackend()

    def close(self):
        if hasattr(self.yolo_backend, 'close'):
            self.yolo_backend.close()

    def predict(self, image):
        start = perf_counter()
        predictions, _, _ = self.yolo_backend.predict(image)
        detections, annotated, _ = self.opencv_backend.predict(image)
        for name in ('traffic_light_red', 'traffic_light_yellow'):
            if any(d['class_name'] == name for d in detections):
                continue
            best = max((d for d in predictions if d['class_name'] == name),
                       key=lambda d: d['confidence'], default=None)
            if best is not None:
                detections.append(best)
                x, y, u, v = (int(round(best[k])) for k in ('x1', 'y1', 'x2', 'y2'))
                cv2.rectangle(annotated, (x, y), (u, v), (0, 160, 255), 2)
                cv2.putText(annotated, name, (x, max(18, y-4)),
                            cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 160, 255), 1)
        return detections, annotated, perf_counter()-start
