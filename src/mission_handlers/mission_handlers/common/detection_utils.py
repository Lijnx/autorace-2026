"""Common helpers for processing YOLO Detection2D messages."""

from typing import Any, Dict, List, Optional


def get_detection_class_name(detection: Any) -> str:
    """
    Return the class name from a Detection2D message.

    The detector_node puts the class name into Detection2D.id.
    """
    return str(getattr(detection, 'id', '')).strip()


def get_detection_confidence(detection: Any) -> float:
    """
    Return the highest confidence among detection hypotheses.

    Return 0.0 if the message has no valid hypotheses.
    """
    results = getattr(detection, 'results', [])

    if not results:
        return 0.0

    confidences = []

    for result in results:
        hypothesis = getattr(result, 'hypothesis', None)

        if hypothesis is None:
            continue

        try:
            confidence = float(hypothesis.score)
        except (AttributeError, TypeError, ValueError):
            continue

        if 0.0 <= confidence <= 1.0:
            confidences.append(confidence)

    return max(confidences, default=0.0)


def get_detections_by_class(
    detections: Any,
    class_name: str,
    min_confidence: float = 0.0,
) -> List[Any]:
    """
    Select detections of one class above the confidence threshold.
    """
    if not 0.0 <= min_confidence <= 1.0:
        raise ValueError('min_confidence must be between 0.0 and 1.0')

    messages = getattr(detections, 'detections', [])

    matching = []

    for detection in messages:
        if get_detection_class_name(detection) != class_name:
            continue

        if get_detection_confidence(detection) < min_confidence:
            continue

        matching.append(detection)

    return matching


def get_best_detection(
    detections: Any,
    class_name: str,
    min_confidence: float = 0.0,
) -> Optional[Any]:
    """
    Return the most confident detection of the requested class.

    Other classes do not affect the selection.
    """
    matching = get_detections_by_class(
        detections,
        class_name,
        min_confidence,
    )

    if not matching:
        return None

    return max(
        matching,
        key=get_detection_confidence,
    )


def parse_detector_status(status_message: Any) -> Dict[str, str]:
    """
    Parse the detector status String message into key-value pairs.

    Example:
        camera=OK; frames_received=100; last_detection=traffic_light_green:0.91

    Returns:
        {
            'camera': 'OK',
            'frames_received': '100',
            'last_detection': 'traffic_light_green:0.91'
        }
    """
    if hasattr(status_message, 'data'):
        status_text = str(status_message.data)
    else:
        status_text = str(status_message)

    parsed = {}

    for part in status_text.split(';'):
        part = part.strip()

        if '=' not in part:
            continue

        key, value = part.split('=', 1)

        key = key.strip()
        value = value.strip()

        if key:
            parsed[key] = value

    return parsed


def is_camera_healthy(status_message: Any) -> bool:
    """
    Return True only when the detector reports camera=OK.

    WAITING, STALE, missing or malformed status are not healthy.
    """
    status = parse_detector_status(status_message)

    return status.get('camera', '').upper() == 'OK'
