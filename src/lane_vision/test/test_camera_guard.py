from types import SimpleNamespace

import numpy as np
import pytest

from lane_vision.camera_guard import picture_fault


def picture(image):
    return SimpleNamespace(width=640, height=480, encoding='bgr8', step=1920, data=image.tobytes())


@pytest.mark.parametrize('level', [0, 100, 255])
def test_uniform_and_incomplete(level):
    frame = picture(np.full((480, 640, 3), level, np.uint8))
    assert picture_fault(frame) == 'camera_covered'
    frame.data = frame.data[:-1]
    assert picture_fault(frame) == 'incomplete_frame'


def test_low_variance_but_sharp():
    # The former std > 8 test rejected this scene even with sharp edges.
    frame = np.full((480, 640, 3), 100, np.uint8)
    frame[:, 156:164] = frame[:, 476:484] = 132
    assert np.std(frame) < 8 and np.ptp(frame) < 40
    assert picture_fault(picture(frame)) is None


def test_defocused_dark_noise():
    frame = np.random.default_rng(116).integers(0, 48, (480, 640, 3), dtype=np.uint8)
    assert np.std(frame) > 8 and np.ptp(frame) > 40
    assert picture_fault(picture(frame)) == 'camera_covered'
