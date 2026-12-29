"""Regression: signed stripe angles, message types, empty frames and class IDs."""
from pathlib import Path

import cv2
import numpy as np
import pytest
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image

from object_detection.backends.hybrid_backend import HybridBackend
from object_detection.backends.opencv_backend import OpenCVBackend
from object_detection.backends.rknn_backend import RKNNBackend
from object_detection.backends.base_backend import EXPECTED_CLASSES
from object_detection.detector_node import backend, to_detection


IMAGES = Path(__file__).resolve().parents[2] / 'images'


@pytest.mark.parametrize('width', [None, 640])
@pytest.mark.parametrize('name,expected', [
    ('sh_down_more', 'barrier_closed'), ('sh_down_next_to', 'barrier_closed'),
    ('sh_up_more', 'barrier_open'), ('sh_up_next_to', 'barrier_open'),
    ('traffic_light_red', 'traffic_light_red'), ('traffic_light_green', 'traffic_light_green'),
])
def test_images(name, expected, width):
    image = cv2.imread(str(IMAGES / (name+'.png')))
    if width:
        image = cv2.resize(image, (width, 480), interpolation=cv2.INTER_AREA)
    results, debug, _ = OpenCVBackend().predict(image)
    assert debug.shape == image.shape
    assert [r['class_name'] for r in results] == [expected]
    h, w = image.shape[:2]
    result = results[0]
    result['x1'] = np.float32(result['x1'])
    msg = to_detection(result, Image(height=h, width=w))
    assert msg.id == expected
    assert serialize_message(msg)


def test_unknown_and_red_clutter():
    image = np.zeros((480, 640, 3), np.uint8)
    assert not OpenCVBackend().predict(image)[0]
    for y in range(140, 211, 15):
        image[y:y+7, 245:280, 2] = 255
    assert not OpenCVBackend().predict(image)[0]


def test_clipped_red_led_and_dim_green_reflection():
    # A small red lamp with a desaturated centre, as in the physical start.
    hsv = np.zeros((480, 640, 3), np.uint8)
    hsv[165:168, 141:144] = (174, 36, 255)
    hsv[165, 141] = (175, 97, 239)
    hsv[190:194, 479:483] = (77, 176, 220)
    detector = OpenCVBackend().traffic_light_detector
    assert detector.detect(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))['class_id'] == 0
    hsv[165:168, 141:144] = 0
    assert detector.detect(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)) is None


def test_four_pixel_red_core_on_boot_121():
    # HSV of the illuminated 2x2 core at x=120, y=205 on the physical start.
    hsv = np.zeros((480, 640, 3), np.uint8)
    hsv[205:207, 120:122] = [[(1, 87, 255), (1, 115, 243)],
                             [(3, 105, 255), (5, 56, 255)]]
    detector = OpenCVBackend().traffic_light_detector
    assert detector.detect(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))['class_id'] == 0
    for color in [(70, 220, 255), (21, 200, 255), (2, 30, 255), (0, 100, 220)]:
        hsv[205:207, 120:122] = color
        assert detector.detect(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)) is None


def test_red_led_boot_129():
    # 4x2 warm component, with two dimmer pixels on the edges.
    hsv = np.zeros((480, 640, 3), np.uint8)
    led = hsv[207:209, 100:104]
    led[:] = [[(179, 150, 168), (9, 60, 254), (6, 75, 249), (179, 176, 159)],
              [(178, 167, 151), (1, 88, 248), (0, 77, 255), (0, 128, 197)]]
    detector = OpenCVBackend().traffic_light_detector
    assert detector.detect(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))['class_id'] == 0
    for color in [(70, 180, 255), (2, 40, 255), (2, 180, 232)]:
        led[:] = color
        assert detector.detect(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)) is None


@pytest.mark.parametrize('x,y', [(134, 227), (510, 239), (317, 214), (64, 250)])
def test_physical_start_130_moved_housing(x, y):
    # Green LED from boot 130. Its clipped core separates the coloured pixels.
    green = np.array([
        [(75, 251, 124), (78, 194, 160), (78, 205, 199), (77, 250, 158), (74, 255, 125)],
        [(80, 120, 213), (88, 75, 255), (86, 67, 255), (80, 85, 228), (77, 214, 154)],
        [(82, 107, 246), (90, 70, 255), (92, 26, 255), (85, 33, 255), (78, 182, 171)],
        [(79, 163, 189), (82, 105, 255), (81, 54, 255), (77, 82, 234), (76, 212, 147)],
        [(75, 230, 131), (77, 208, 151), (75, 214, 163), (75, 246, 139), (72, 244, 111)],
    ], dtype=np.uint8)
    detector = backend('opencv', None, 'auto', physical_start=True).traffic_light_detector
    hsv = np.zeros((480, 640, 3), np.uint8)

    def detect():
        return detector.detect(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))

    red = hsv[y-12:y-10, x+1:x+3]
    red[:] = (2, 170, 255)
    assert detect()['class_id'] == detect()['class_id'] == 0
    hsv[150:155, 410:415] = green
    assert detect()['class_id'] == 0
    red[:] = 0
    assert detect() is None  # unrelated green, even when the red is off
    hsv[y:y+5, x:x+5] = green
    assert detect()['class_id'] == 2
    red[:] = (2, 170, 255)
    assert detect()['class_id'] == 0  # conflicting signals in one housing


@pytest.mark.parametrize('rim', [224, 226])
def test_green_led_with_clipped_core_boot_126(rim):
    # 5x4 lamp crop from race 126, +0.644 s relative to boot-126.once.
    hsv = np.zeros((480, 640, 3), np.uint8)
    led = hsv[222:226, 141:146]
    led[:] = [[(74, 215, 133), (79, 180, 201), (80, 191, 198), (77, 197, 181), (75, 248, 141)],
              [(78, 132, 211), (91, 50, 253), (90, 56, 255), (86, 71, 255), (79, 138, 185)],
              [(76, 127, 207), (82, 35, 255), (89, 34, 253), (87, 71, 255), (79, 126, 207)],
              [(74, 200, 139), (77, 132, 221), (79, 140, rim), (80, 166, 211), (77, 243, 146)]]
    detector = OpenCVBackend().traffic_light_detector

    def detect():
        return detector.detect(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))

    assert detect()['class_name'] == 'traffic_light_green'
    hsv[215:218, 142:145] = (2, 150, 255)
    assert detect() is None  # conflicting red lamp
    hsv[215:218, 142:145] = 0
    led[1:3, 1:4] = 0
    led[0, 0] = led[0, 4] = (0, 0, 255)
    assert detect() is None  # bright neighbours outside the ring


def test_hybrid_single_owner():
    class Model:
        def predict(self, image):
            return ([dict(class_name=label, confidence=.9) for label in
                     ('traffic_light_red', 'parking_free', 'barrier_open')], image, .01)
    image = cv2.imread(str(IMAGES / 'traffic_light_red.png'))
    assert [r['class_name'] for r in HybridBackend(Model()).predict(image)[0]] == ['traffic_light_red']


def test_flag_at_right_edge_on_boot_148():
    # Original positions, only the upper right crop retained from each frame.
    detector = OpenCVBackend().barrier_detector
    image = np.zeros((480, 640, 3), np.uint8)
    for name in ('lifting148', 'raised148'):
        crop = cv2.imread(str(Path(__file__).parent / (name+'.png')))
        image.fill(0)
        image[:crop.shape[0], -crop.shape[1]:] = crop
        detection = detector.detect(image)
        if name == 'lifting148':
            assert detection is None
        else:
            assert detection['state'] == 'barrier_open'
    # Both orientations in one frame must not authorize crossing.
    image[125:220, 260:320] = 235
    for y in (140, 160, 180, 200):
        image[y:y+8, 270:310] = (0, 0, 230)
    assert detector.detect(image) is None
    image[:80] = 0
    assert detector.detect(image)['state'] == 'barrier_closed'


@pytest.mark.parametrize('angle', [30, 40, 50, 60, 70, 80, 90])
def test_partial_flag_follows_boom_axis(angle):
    image = np.zeros((480, 640, 3), np.uint8)
    image[:145, 310:] = 230
    axis = np.array([np.cos(np.radians(angle)), np.sin(np.radians(angle))])
    normal = np.array([axis[1], -axis[0]])
    pivot = np.array([555, 225])
    for i in range(2):
        centre = pivot - 200*axis + 21*i*normal
        rect = cv2.boxPoints((tuple(centre), (42, 8), angle-22))
        cv2.fillConvexPoly(image, rect.astype(np.int32), (0, 0, 230))
    detector = OpenCVBackend().barrier_detector
    assert detector.detect(image) is None
    cv2.line(image, tuple(np.int32(pivot-60*axis)), tuple(np.int32(pivot+10*axis)),
             (230, 230, 230), 17)
    for i in range(3):
        rect = cv2.boxPoints((tuple(pivot-21*i*axis), (11, 6), angle))
        cv2.fillConvexPoly(image, rect.astype(np.int32), (0, 0, 230))
    detection = detector.detect(image)
    if angle < 45:
        assert detection is None
    else:
        assert detection['state'] == 'barrier_open'


def test_boot_149_flag_and_shaft_are_independent():
    crop = cv2.imread(str(Path(__file__).with_name('raised149.png')))
    image = np.zeros((480, 640, 3), np.uint8)
    image[:crop.shape[0], -crop.shape[1]:] = crop
    detector = OpenCVBackend().barrier_detector
    assert detector.detect(image)['state'] == 'barrier_open'
    flag = image.copy()
    flag[26:] = 0
    assert detector.detect(flag)['state'] == 'barrier_open'
    image[:26] = 0
    assert detector.detect(image)['state'] == 'barrier_open'
    image[180:210] = 0  # one decal missing
    assert detector.detect(image) is None


def test_vertical_fragments_at_top_right_do_not_signal_open():
    image = np.zeros((480, 640, 3), np.uint8)
    image[:55, 624:] = 220
    image[:11, 628:] = (0, 0, 230)
    image[26:54, 628:] = (0, 0, 230)
    assert OpenCVBackend().barrier_detector.detect(image) is None


def test_cropped_flag_and_boom_need_white_gaps():
    # Geometry from the physical gate; deliberately exclude people and scenery.
    image = np.zeros((480, 640, 3), np.uint8)
    image[:40, 365:455] = 235
    for centre in [(400, 18), (419, 4)]:
        rect = cv2.boxPoints((centre, (42, 9), 30)).astype(np.int32)
        cv2.fillConvexPoly(image, rect, (0, 0, 230))
    detector = OpenCVBackend().barrier_detector
    assert detector.detect(image)['state'] == 'barrier_open'
    image[image[:, :, 0] > 0] = 0
    assert detector.detect(image) is None
    cv2.line(image, (493, 138), (548, 205), (220, 220, 220), 15)
    for centre in [(507, 154), (520, 171), (533, 187)]:
        rect = cv2.boxPoints((centre, (11, 6), 50)).astype(np.int32)
        cv2.fillConvexPoly(image, rect, (0, 0, 230))
    assert detector.detect(image)['state'] == 'barrier_open'
    image[:45] = 0
    assert detector.detect(image)['state'] == 'barrier_open'
    image[image[:, :, 0] > 0] = 0
    assert detector.detect(image) is None


def test_rknn_letterbox_and_decoder_without_device():
    model = RKNNBackend.__new__(RKNNBackend)
    model.image_size, model.confidence, model.iou_threshold = 640, .25, .45
    model.max_detections, model.class_names = 300, EXPECTED_CLASSES
    image = np.zeros((480, 640, 3), np.uint8)
    tensor, scale, left, top = model.preprocess(image)
    assert tensor.shape == (1, 640, 640, 3) and top == 80
    output = np.zeros((1, 11, 8400), np.float32)
    output[0, :5, 0] = [635, 160, 12, 8, .9]
    results = model.decode_outputs([output], image.shape[:2], scale, left, top)
    assert results[0]['x2'] == 640 and results[0]['y1'] == 76
    assert results[0]['class_name'] == 'traffic_light_red'
    output[0, 0, 1] = np.nan
    with pytest.raises(RuntimeError, match='NaN'):
        model.decode_outputs([output], image.shape[:2], scale, left, top)
