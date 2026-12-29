import cv2
from pathlib import Path
from object_detection.vision.barrier_detector import BarrierDetector


IMAGE_DIR = Path(__file__).resolve().parents[2] / "src/images"

TEST_IMAGES = {
    "sh_down_more.png": "barrier_closed",
    "sh_down_next_to.png": "barrier_closed",
    "sh_up_more.png": "barrier_open",
    "sh_up_next_to.png": "barrier_open",
}

detector = BarrierDetector()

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

    total += 1

    print(f"\n========== {filename} ==========")
    print("Expected:", expected)

    if detection is None:
        print("Detected: UNKNOWN")
        continue

    print("Detected:", detection['state'])
    print("Angle:", round(detection['angle'], 1))
    print("Contours:", detection['contour_count'])
    print("Confidence:", detection['confidence'])
    print("Bounding box:", detection['bbox'])

    if detection['state'] == expected:
        correct += 1
        print("RESULT: OK")
    else:
        print("RESULT: FAIL")

print("\n========== FINAL RESULT ==========")
print(f"Correct: {correct}/{total}")
