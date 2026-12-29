import cv2
from pathlib import Path

from object_detection.vision.traffic_light_detector import (
    TrafficLightDetector,
)


IMAGE_DIR = Path(__file__).resolve().parents[2] / "src/images"

TEST_IMAGES = {
    "traffic_light_red.png": False,
    "traffic_light_green.png": True,
}

detector = TrafficLightDetector()

correct = 0
total = 0

for filename, expected in TEST_IMAGES.items():
    image = cv2.imread(str(IMAGE_DIR / filename))

    if image is None:
        print("ERROR:", filename)
        continue

    height, width = image.shape[:2]

    image = cv2.resize(
        image,
        (640, round(height * 640 / width)),
        interpolation=cv2.INTER_AREA,
    )

    detection = detector.detect(image)

    detected = detection is not None and detection['class_name'] == 'traffic_light_green'

    total += 1

    print(f"\n========== {filename} ==========")
    print("Expected green:", expected)
    print("Detected green:", detected)

    if detection is not None:
        print("Class:", detection['class_name'])
        print("Confidence:", round(detection['confidence'], 2))
        print("Bright pixels:", detection['bright_pixels'])
        print(
            "ROI:",
            (
                detection['x1'],
                detection['y1'],
                detection['x2'],
                detection['y2'],
            )
        )

    if detected == expected:
        correct += 1
        print("RESULT: OK")
    else:
        print("RESULT: FAIL")

print("\n========== FINAL RESULT ==========")
print(f"Correct: {correct}/{total}")
