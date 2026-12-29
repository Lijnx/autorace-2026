import cv2
import numpy as np
from pathlib import Path
from itertools import product

IMAGE_DIR = Path(__file__).resolve().parents[2] / "src/images"

IMAGES = {
    "sh_down_more.png": "CLOSED",
    "sh_down_next_to.png": "CLOSED",
    "sh_up_more.png": "OPEN",
    "sh_up_next_to.png": "OPEN",
}

RED_RANGES = [
    (np.array([0, 80, 60]), np.array([10, 255, 255])),
    (np.array([170, 80, 60]), np.array([180, 255, 255])),
]

MIN_AREA = 40
MIN_ASPECT_RATIO = 3.0

SCALES = [0.75, 1.0, 1.25]
BRIGHTNESS = [0.7, 1.0, 1.3]
BLUR = [0, 3, 5]


def detect_barrier(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)

    for lower, upper in RED_RANGES:
        mask |= cv2.inRange(hsv, lower, upper)

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    angles = []

    for contour in contours:
        area = cv2.contourArea(contour)

        if area < MIN_AREA:
            continue

        rect = cv2.minAreaRect(contour)
        (_, _), (w, h), angle = rect

        if min(w, h) == 0:
            continue

        aspect_ratio = max(w, h) / min(w, h)

        if aspect_ratio < MIN_ASPECT_RATIO:
            continue

        if w < h:
            angle += 90

        angles.append(angle)

    if len(angles) < 3:
        return "UNKNOWN", None, len(angles)

    median_angle = float(np.median(angles))

    if -35 <= median_angle <= 15:
        state = "CLOSED"
    elif 60 <= median_angle <= 90:
        state = "OPEN"
    else:
        state = "UNKNOWN"

    return state, median_angle, len(angles)


def transform_image(image, scale, brightness, blur):
    h, w = image.shape[:2]

    matrix = cv2.getRotationMatrix2D(
        (w / 2, h / 2), 0, scale
    )

    transformed = cv2.warpAffine(
        image,
        matrix,
        (w, h),
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=(0, 0, 0)
    )

    transformed = cv2.convertScaleAbs(
        transformed,
        alpha=brightness,
        beta=0
    )

    if blur > 0:
        transformed = cv2.GaussianBlur(
            transformed,
            (blur, blur),
            0
        )

    return transformed


total = 0
correct = 0
failed = []

for filename, expected in IMAGES.items():
    image = cv2.imread(str(IMAGE_DIR / filename))

    if image is None:
        print("ERROR:", filename)
        continue

    print(f"\n========== {filename} ==========")
    print("Expected:", expected)

    image_correct = 0
    image_total = 0

    for scale, brightness, blur in product(
        SCALES, BRIGHTNESS, BLUR
    ):
        transformed = transform_image(
            image, scale, brightness, blur
        )

        state, angle, count = detect_barrier(transformed)

        passed = state == expected

        total += 1
        image_total += 1

        if passed:
            correct += 1
            image_correct += 1
        else:
            failed.append(
                (filename, scale, brightness, blur,
                 state, angle, count)
            )

        angle_text = (
            f"{angle:.1f}" if angle is not None else "N/A"
        )

        print(
            f"scale={scale:.2f} "
            f"brightness={brightness:.1f} "
            f"blur={blur}: "
            f"state={state:7} "
            f"angle={angle_text:>5} "
            f"contours={count:2} "
            f"{'OK' if passed else 'FAIL'}"
        )

    print(
        f"RESULT: {image_correct}/{image_total} correct"
    )

print("\n========== FINAL RESULT ==========")
print(f"Correct: {correct}/{total}")

if total:
    print(f"Accuracy: {100 * correct / total:.1f}%")

print(f"Failures: {len(failed)}")

if failed:
    print("\n========== FAILED CASES ==========")

    for item in failed:
        print(item)

print("\nRobustness test completed.")
