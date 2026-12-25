import rclpy

from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray
from vision_msgs.msg import ObjectHypothesisWithPose


class MockParkingDetector(Node):

    def __init__(self):
        super().__init__('mock_parking_detector')

        self.detection_publisher = self.create_publisher(
            Detection2DArray,
            '/perception/detections',
            10,
        )

        self.status_publisher = self.create_publisher(
            String,
            '/perception/detector_status',
            10,
        )

        self.frame = 0
        self.timer = self.create_timer(0.5, self.publish_data)

        self.get_logger().info('Mock parking detector started')

    def publish_data(self):
        status = String()
        status.data = 'camera=OK; frames_received=100; frames_processed=100'
        self.status_publisher.publish(status)

        message = Detection2DArray()

        class_name = (
            'parking_free'
            if self.frame < 8
            else 'parking_occupied'
        )

        class_id = '3' if class_name == 'parking_free' else '4'

        detection = Detection2D()
        detection.id = class_name

        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = class_id
        result.hypothesis.score = 0.95

        detection.results.append(result)
        message.detections.append(detection)

        self.detection_publisher.publish(message)

        self.get_logger().info(
            f'Published frame {self.frame}: {class_name}'
        )

        self.frame += 1


def main():
    rclpy.init()
    node = MockParkingDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
