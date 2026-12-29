from pathlib import Path

import numpy as np
import pytest
import yaml

from lane_vision.vision import LaneDetector


def test_overlay_preserves_input_and_ignores_outside_pixels():
    root = Path(__file__).resolve().parents[1]
    params = yaml.safe_load((root / 'config/lane.yaml').read_text())['lane_follower']['ros__parameters']
    k = [204., 0., 320., 0., 204., 240., 0., 0., 1.]
    detector = LaneDetector(k, [], params)
    frame = np.zeros((480, 640, 3), np.uint8)
    obs = detector.detect(frame)
    obs.white[:] = 255
    debug = detector.debug(frame, obs)
    assert debug.any() and not frame.any()
    with pytest.raises(ValueError, match='lookahead'):
        LaneDetector(k, [], dict(params, lookahead_m=.01))
