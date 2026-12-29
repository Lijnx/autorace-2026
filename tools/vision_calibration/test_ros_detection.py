import time
from pathlib import Path

import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray


IMAGE_DIR = Path(__file__).resolve().parents[2] / "src/images"

TEST_IMAGES = {
    "sh_down_more.png": "barrier_closed",
    "sh_down_next_to.png": "barrier_closed",
    "sh_up_more.png": "barrier_open",
    "sh_up_next_to.png": "barrier_open",
    "traffic_light_red.png": "traffic_light_red",
    "traffic_light_green.png": "traffic_light_green",
}


class CameraTester(Node):

    def __init__(self):
        super().__init__("opencv_ros_camera_tester")

        self.publisher = self.create_publisher(
            Image,
            "/camera/image_raw",
            qos_profile_sensor_data,
        )

        self.subscription = self.create_subscription(
            Detection2DArray,
            "/perception/detections",
            self.detection_callback,
            10,
        )

        self.received = []

    def detection_callback(self, msg):
        self.received.append([
            detection.id
            for detection in msg.detections
        ])

    def publish_image(self, image):
        height, width = image.shape[:2]

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "test_camera"
        msg.height = height
        msg.width = width
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = width * 3
        msg.data = image.tobytes()

        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = CameraTester()

    try:
        print("Waiting for detector...")

        deadline = time.monotonic() + 10

        while node.publisher.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError("Detector not connected")

            rclpy.spin_once(node, timeout_sec=0.05)

        print("Detector connected.")

        correct = 0

        for filename, expected in TEST_IMAGES.items():
            image = cv2.imread(str(IMAGE_DIR / filename))

            if image is None:
                raise RuntimeError(f"Cannot load {filename}")

            image = cv2.resize(
                image,
                (640, 480),
                interpolation=cv2.INTER_AREA,
            )

            node.received.clear()

            print(f"\n========== {filename} ==========")
            print("Expected:", expected)

            # Publish at 5 FPS for 2 seconds.
            start = time.monotonic()
            next_publish = start
            published = 0

            while time.monotonic() - start < 2.0:
                now = time.monotonic()

                if now >= next_publish:
                    node.publish_image(image)
                    published += 1
                    next_publish += 0.2

                rclpy.spin_once(node, timeout_sec=0.01)

            # Wait for the last messages to arrive.
            deadline = time.monotonic() + 1.0

            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)

                if node.received:
                    break

            print("Published frames:", published)
            print("Received messages:", len(node.received))

            if not node.received:
                print("RESULT: NO MESSAGE")
                continue

            detected = node.received[-1]

            print("Detected:", detected)

            if expected is None:
                passed = "traffic_light_green" not in detected
            else:
                passed = expected in detected

            if passed:
                correct += 1
                print("RESULT: OK")
            else:
                print("RESULT: FAIL")

        print("\n========== FINAL RESULT ==========")
        print(f"Correct: {correct}/6")

        if correct != 6:
            raise RuntimeError("ROS detection test failed")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
