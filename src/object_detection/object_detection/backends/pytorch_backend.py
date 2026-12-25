import time

import torch
from ultralytics import YOLO


EXPECTED_CLASSES = [
    'traffic_light_red',
    'traffic_light_yellow',
    'traffic_light_green',
    'parking_free',
    'parking_occupied',
    'barrier_open',
    'barrier_closed',
]


class PyTorchBackend:

    def __init__(
        self,
        model_path,
        device='auto',
        confidence=0.25,
        image_size=640,
        validate_classes=True,
    ):
        self.model_path = model_path
        self.confidence = confidence
        self.image_size = image_size

        print('[YOLO] Initializing PyTorch backend', flush=True)
        print(f'[YOLO] Model path: {model_path}', flush=True)

        if device == 'auto':
            device = '0' if torch.cuda.is_available() else 'cpu'

        if device != 'cpu' and not torch.cuda.is_available():
            raise RuntimeError(
                f'CUDA device "{device}" requested, but CUDA is unavailable'
            )

        self.device = device

        print(f'[YOLO] Device: {self.device}', flush=True)
        print(f'[YOLO] PyTorch: {torch.__version__}', flush=True)
        print(
            f'[YOLO] CUDA available: {torch.cuda.is_available()}',
            flush=True,
        )

        start = time.perf_counter()

        self.model = YOLO(model_path)

        load_time = time.perf_counter() - start

        print(
            f'[YOLO] Model loaded in {load_time:.2f} seconds',
            flush=True,
        )

        raw_names = self.model.names

        if isinstance(raw_names, dict):
            self.class_names = [
                raw_names[i] for i in range(len(raw_names))
            ]
        else:
            self.class_names = list(raw_names)

        print('[YOLO] Model classes:', flush=True)

        for class_id, class_name in enumerate(self.class_names):
            print(
                f'[YOLO]   {class_id}: {class_name}',
                flush=True,
            )

        if validate_classes and self.class_names != EXPECTED_CLASSES:
            raise RuntimeError(
                'Model classes do not match the expected seven classes.\n'
                f'Expected: {EXPECTED_CLASSES}\n'
                f'Actual:   {self.class_names}'
            )

        print(
            f'[YOLO] Class validation: {"OK" if validate_classes else "disabled"}',
            flush=True,
        )

        if self.device != 'cpu':
            print(
                f'[YOLO] CUDA device name: {torch.cuda.get_device_name(0)}',
                flush=True,
            )

        print('[YOLO] Backend initialized successfully', flush=True)

    def predict(self, image):
        start = time.perf_counter()

        results = self.model.predict(
            source=image,
            conf=self.confidence,
            imgsz=self.image_size,
            device=self.device,
            verbose=False,
        )

        inference_time = time.perf_counter() - start

        detections = []
        annotated_image = image.copy()

        if not results:
            return detections, annotated_image, inference_time

        result = results[0]

        if result.boxes is not None:
            for box in result.boxes:
                class_id = int(box.cls[0].item())
                confidence = float(box.conf[0].item())

                x1, y1, x2, y2 = (
                    float(value)
                    for value in box.xyxy[0].tolist()
                )

                if class_id < 0 or class_id >= len(self.class_names):
                    continue

                class_name = self.class_names[class_id]

                detections.append({
                    'class_id': class_id,
                    'class_name': class_name,
                    'confidence': confidence,
                    'x1': x1,
                    'y1': y1,
                    'x2': x2,
                    'y2': y2,
                })

        annotated_image = result.plot()

        return detections, annotated_image, inference_time
