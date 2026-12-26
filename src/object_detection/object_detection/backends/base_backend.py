from abc import ABC, abstractmethod


EXPECTED_CLASSES = [
    'traffic_light_red',
    'traffic_light_yellow',
    'traffic_light_green',
    'parking_free',
    'parking_occupied',
    'barrier_open',
    'barrier_closed',
]


class DetectionBackend(ABC):
    """
    Common interface for object detection backends.

    Every backend must implement predict(image).

    Returns:
        detections: list of dictionaries containing:
            class_id
            class_name
            confidence
            x1, y1, x2, y2

        annotated_image: BGR image with detection visualizations.

        inference_time: inference duration in seconds.
    """

    @abstractmethod
    def predict(self, image):
        raise NotImplementedError
