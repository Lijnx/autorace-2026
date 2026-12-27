import cv2
import numpy as np
from pathlib import Path


IMAGE_DIR = Path(__file__).resolve().parents[2] / "src/images"
OUTPUT_DIR = Path(__file__).resolve().parents[2] / "local/colors"

OUTPUT_DIR.mkdir(exist_ok=True, parents=True)

TRAFFIC_IMAGES = [
    "traffic_light_red.png",
    "traffic_light_green.png",
]

# HSV thresholds
COLOR_RANGES = {
    "red_1": (
        np.array([0, 80, 60]),
        np.array([10, 255, 255]),
    ),
    "red_2": (
        np.array([170, 80, 60]),
        np.array([180, 255, 255]),
    ),
    "green": (
        np.array([35, 60, 50]),
        np.array([90, 255, 255]),
    ),
}


def process_image(filename):
    image = cv2.imread(str(IMAGE_DIR / filename))

    if image is None:
        print(f"Cannot read: {filename}")
        return

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    debug = image.copy()

    print(f"\n========== {filename} ==========")

    for color, (lower, upper) in COLOR_RANGES.items():
        mask = cv2.inRange(hsv, lower, upper)

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )

        candidates = []

        for contour in contours:
            area = cv2.contourArea(contour)

            if area < 5:
                continue

            x, y, w, h = cv2.boundingRect(contour)
            candidates.append((area, x, y, w, h))

        candidates.sort(reverse=True)

        print(f"\n{color}: {len(candidates)} candidates")

        for area, x, y, w, h in candidates[:10]:
            print(
                f"area={area:.0f}, "
                f"x={x}, y={y}, "
                f"w={w}, h={h}"
            )

            cv2.rectangle(
                debug,
                (x, y),
                (x + w, y + h),
                (0, 255, 0),
                2,
            )

            cv2.putText(
                debug,
                f"{color}: {area:.0f}",
                (x, max(20, y - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                1,
            )

        cv2.imwrite(
            str(OUTPUT_DIR / f"{Path(filename).stem}_{color}_mask.png"),
            mask,
        )

    cv2.imwrite(
        str(OUTPUT_DIR / f"{Path(filename).stem}_result.png"),
        debug,
    )


def main():
    for filename in TRAFFIC_IMAGES:
        process_image(filename)

    print("\nDebug images saved to:", OUTPUT_DIR)


if __name__ == "__main__":
    main()
