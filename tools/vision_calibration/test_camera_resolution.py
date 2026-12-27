import cv2
import numpy as np
from pathlib import Path

IMAGE_DIR = Path(__file__).resolve().parents[2] / "src/images"
TARGET_WIDTH = 640

# Координаты зелёной лампы в исходных фотографиях
GREEN_ROI = (488, 465, 518, 492)

GREEN_RANGE = (
    np.array([35, 60, 50]),
    np.array([90, 255, 255])
)

RED_RANGES = [
    (np.array([0, 80, 60]), np.array([10, 255, 255])),
    (np.array([170, 80, 60]), np.array([180, 255, 255])),
]

BARRIER_IMAGES = {
    "sh_down_more.png": "CLOSED",
    "sh_down_next_to.png": "CLOSED",
    "sh_up_more.png": "OPEN",
    "sh_up_next_to.png": "OPEN",
}


def resize_image(image):
    scale = TARGET_WIDTH / image.shape[1]

    width = TARGET_WIDTH
    height = round(image.shape[0] * scale)

    resized = cv2.resize(
        image,
        (width, height),
        interpolation=cv2.INTER_AREA
    )

    return resized, scale


def inspect_traffic_light():
    print("\n========== TRAFFIC LIGHT ==========")

    for filename in [
        "traffic_light_red.png",
        "traffic_light_green.png"
    ]:
        image = cv2.imread(str(IMAGE_DIR / filename))

        if image is None:
            print("ERROR:", filename)
            continue

        resized, scale = resize_image(image)

        x1, y1, x2, y2 = [
            round(value * scale)
            for value in GREEN_ROI
        ]

        hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
        roi = hsv[y1:y2, x1:x2]

        mask = cv2.inRange(
            roi,
            GREEN_RANGE[0],
            GREEN_RANGE[1]
        )

        values = roi[:, :, 2][mask > 0]

        print(f"\n{filename}")
        print("Resolution:", resized.shape[1], "x", resized.shape[0])
        print("ROI:", (x1, y1, x2, y2))
        print("Green pixels:", len(values))

        if len(values):
            print("V mean:", round(float(np.mean(values)), 1))
            print("V median:", round(float(np.median(values)), 1))
            print("V > 150:", int(np.count_nonzero(values > 150)))


def inspect_barrier():
    print("\n========== BARRIER ==========")

    for filename, expected in BARRIER_IMAGES.items():
        image = cv2.imread(str(IMAGE_DIR / filename))

        if image is None:
            print("ERROR:", filename)
            continue

        resized, scale = resize_image(image)

        hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)

        for lower, upper in RED_RANGES:
            mask |= cv2.inRange(hsv, lower, upper)

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        angles = []

        # Порог площади пересчитан пропорционально масштабу.
        min_area = 40 * scale ** 2

        for contour in contours:
            area = cv2.contourArea(contour)

            if area < min_area:
                continue

            rect = cv2.minAreaRect(contour)
            (_, _), (w, h), angle = rect

            if min(w, h) == 0:
                continue

            aspect = max(w, h) / min(w, h)

            if aspect < 3.0:
                continue

            if w < h:
                angle += 90

            angles.append(angle)

        print(f"\n{filename}")
        print("Expected:", expected)
        print("Resolution:", resized.shape[1], "x", resized.shape[0])
        print("Red pixels:", cv2.countNonZero(mask))
        print("Accepted contours:", len(angles))

        if angles:
            median = float(np.median(angles))

            state = (
                "CLOSED" if -35 <= median <= 15
                else "OPEN" if 60 <= median <= 90
                else "UNKNOWN"
            )

            print("Angles:", [round(a, 1) for a in sorted(angles)])
            print("Median:", round(median, 1))
            print("Detected:", state)
            print("Result:", "OK" if state == expected else "FAIL")
        else:
            print("Detected: UNKNOWN")


inspect_traffic_light()
inspect_barrier()

print("\nResolution calibration completed.")
