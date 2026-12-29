"""Camera to stamped Detection2DArray. A valid empty frame is a heartbeat."""
import math

from cv_bridge import CvBridge
from lane_vision.camera_guard import picture_fault
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from .backends.base_backend import EXPECTED_CLASSES


def backend(name, yolo, device, *, physical_start=False, **kwargs):
    if name == 'opencv':
        from .backends.opencv_backend import OpenCVBackend
        return OpenCVBackend(physical_start=physical_start)
    kind = yolo if name == 'hybrid' else name
    if kind == 'pytorch':
        from .backends.pytorch_backend import PyTorchBackend
        model = PyTorchBackend(device=device, **kwargs)
    elif kind == 'rknn':
        from .backends.rknn_backend import RKNNBackend
        model = RKNNBackend(**kwargs)
    else:
        raise ValueError(f'Unsupported backend: {kind}')
    if name == 'hybrid':
        from .backends.hybrid_backend import HybridBackend
        return HybridBackend(model)
    return model


def to_detection(item, frame):
    x, y, u, v, score = (float(item[k]) for k in ('x1', 'y1', 'x2', 'y2', 'confidence'))
    label = item['class_name']
    if (not all(map(math.isfinite, (x, y, u, v, score))) or not 0 <= score <= 1
            or not 0 <= x < u <= frame.width or not 0 <= y < v <= frame.height
            or EXPECTED_CLASSES.index(label) != item['class_id']):
        raise ValueError(f'Invalid detection: {item}')
    out = Detection2D(header=frame.header, id=label)
    out.bbox.center.position.x = (x+u)/2
    out.bbox.center.position.y = (y+v)/2
    out.bbox.size_x, out.bbox.size_y = u-x, v-y
    result = ObjectHypothesisWithPose()
    result.hypothesis.class_id = str(item['class_id'])
    result.hypothesis.score = score
    out.results.append(result)
    return out


class DetectorNode(Node):
    def __init__(self, *, physical_start=False):
        super().__init__('detector_node')

        def param(key, default):
            return self.declare_parameter(key, default).value

        name = param('backend', 'opencv')
        self.backend = backend(name, param('yolo_backend', 'pytorch'), param('device', 'auto'),
                               physical_start=physical_start,
                               model_path=param('model_path', 'models/best.pt'),
                               confidence=param('confidence', .25), image_size=param('image_size', 640),
                               validate_classes=param('validate_classes', True))
        self.period = 1 / param('max_fps', 10.)
        self.timeout = param('stale_timeout', .45)
        self.skew = .025 if self.get_parameter('use_sim_time').value else 0.
        self.last = None
        self.error = False
        self.frames = 0
        self.bridge = CvBridge()
        self.out = self.create_publisher(Detection2DArray, '/perception/detections', 1)
        self.status = self.create_publisher(String, '/perception/detector_status', 1)
        self.debug = (self.create_publisher(Image, '/perception/detection_debug', 1)
                      if param('publish_debug', True) else None)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, param('camera_topic', '/camera/image_raw'), self.image, qos)
        self.create_timer(param('status_interval', .25), self.report)
        self.get_logger().info(f'Backend: {name}')

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def image(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if (not -self.skew <= self.now()-stamp <= self.timeout
                or self.last is not None and stamp-self.last < self.period-1e-6):
            return
        try:
            if picture_fault(msg):
                return
            image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            results, debug, _ = self.backend.predict(image)
            if not -self.skew <= self.now()-stamp <= self.timeout:
                return
            data = [to_detection(d, msg) for d in results]
            self.out.publish(Detection2DArray(header=msg.header, detections=data))
            self.last, self.error = stamp, False
            self.frames += 1
            if self.debug and self.debug.get_subscription_count():
                frame = self.bridge.cv2_to_imgmsg(debug, 'bgr8')
                frame.header = msg.header
                self.debug.publish(frame)
        except Exception as exc:
            self.error = True
            self.get_logger().error(f'Failed to process frame: {exc}', throttle_duration_sec=1.)
            self.report()

    def report(self):
        state = 'WAITING'
        if self.last is not None:
            state = 'OK' if -self.skew <= self.now()-self.last <= self.timeout else 'STALE'
        if self.error:
            state = 'ERROR'
        self.status.publish(String(data=f'camera={state}; frames_processed={self.frames}'))


def main():
    rclpy.init()
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if hasattr(node.backend, 'close'):
            node.backend.close()
        node.destroy_node()
        rclpy.try_shutdown()
