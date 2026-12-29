import cv2
from pathlib import Path

from object_detection.backends.opencv_backend import OpenCVBackend


IMAGE_DIR = Path(__file__).resolve().parents[2] / "src/images"

TEST_IMAGES = {
    "sh_down_more.png": "barrier_closed",
    "sh_down_next_to.png": "barrier_closed",
    "sh_up_more.png": "barrier_open",
    "sh_up_next_to.png": "barrier_open",
    "traffic_light_red.png": "traffic_light_red",
    "traffic_light_green.png": "traffic_light_green",
}

backend = OpenCVBackend()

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

    detections, annotated, inference_time = backend.predict(image)

    detected_classes = [
        item['class_name']
        for item in detections
    ]

    total += 1

    print(f"\n========== {filename} ==========")
    print("Expected:", expected)
    print("Detected:", detected_classes)
    print(f"Inference time: {inference_time * 1000:.2f} ms")

    if expected is None:
        passed = len(detections) == 0
    else:
        passed = expected in detected_classes

    if passed:
        correct += 1
        print("RESULT: OK")
    else:
        print("RESULT: FAIL")

print("\n========== FINAL RESULT ==========")
print(f"Correct: {correct}/{total}")
