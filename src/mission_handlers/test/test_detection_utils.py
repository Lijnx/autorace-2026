from types import SimpleNamespace

import pytest

from mission_handlers.common.detection_utils import (
    get_detection_class_name,
    get_detection_confidence,
    get_detections_by_class,
    get_best_detection,
    parse_detector_status,
    is_camera_healthy,
)


def make_detection(class_name, confidence):
    hypothesis = SimpleNamespace(score=confidence)
    result = SimpleNamespace(hypothesis=hypothesis)

    return SimpleNamespace(
        id=class_name,
        results=[result],
    )


def make_array(*detections):
    return SimpleNamespace(detections=list(detections))


def test_get_detection_class_name():
    detection = make_detection('traffic_light_green', 0.95)

    assert get_detection_class_name(detection) == 'traffic_light_green'


def test_get_detection_confidence():
    detection = make_detection('parking_free', 0.87)

    assert get_detection_confidence(detection) == pytest.approx(0.87)


def test_get_detection_confidence_without_results():
    detection = SimpleNamespace(id='parking_free', results=[])

    assert get_detection_confidence(detection) == 0.0


def test_get_detections_by_class():
    detections = make_array(
        make_detection('traffic_light_red', 0.91),
        make_detection('traffic_light_green', 0.85),
        make_detection('traffic_light_green', 0.72),
    )

    result = get_detections_by_class(
        detections,
        'traffic_light_green',
        min_confidence=0.8,
    )

    assert len(result) == 1
    assert get_detection_class_name(result[0]) == 'traffic_light_green'


def test_get_best_detection():
    detections = make_array(
        make_detection('traffic_light_red', 0.99),
        make_detection('traffic_light_green', 0.75),
        make_detection('traffic_light_green', 0.93),
    )

    result = get_best_detection(
        detections,
        'traffic_light_green',
    )

    assert result is not None
    assert get_detection_confidence(result) == pytest.approx(0.93)


def test_get_best_detection_when_class_missing():
    detections = make_array(
        make_detection('traffic_light_red', 0.99),
    )

    result = get_best_detection(
        detections,
        'traffic_light_green',
    )

    assert result is None


def test_parse_detector_status():
    message = SimpleNamespace(
        data=(
            'camera=OK; '
            'frames_received=100; '
            'last_detection=traffic_light_green:0.91'
        )
    )

    result = parse_detector_status(message)

    assert result['camera'] == 'OK'
    assert result['frames_received'] == '100'
    assert result['last_detection'] == 'traffic_light_green:0.91'


def test_camera_health():
    assert is_camera_healthy('camera=OK; frames_received=100')
    assert not is_camera_healthy('camera=STALE; frames_received=100')
    assert not is_camera_healthy('camera=WAITING')
    assert not is_camera_healthy('frames_received=100')


def test_invalid_confidence_threshold():
    detections = make_array()

    with pytest.raises(ValueError):
        get_detections_by_class(
            detections,
            'parking_free',
            min_confidence=1.5,
        )
