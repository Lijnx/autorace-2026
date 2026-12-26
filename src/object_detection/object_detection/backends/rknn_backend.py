
import os
import time

import cv2
import numpy as np

from object_detection.backends.base_backend import (
    DetectionBackend,
    EXPECTED_CLASSES,
)


class RKNNBackend(DetectionBackend):

    def __init__(
        self,
        model_path,
        confidence=0.25,
        image_size=640,
        validate_classes=True,
    ):
        self.model_path = model_path
        self.confidence = confidence
        self.image_size = image_size
        self.validate_classes = validate_classes
        self.iou_threshold = 0.45
        self.max_detections = 300

        if not os.path.isfile(self.model_path):
            raise FileNotFoundError(
                f'RKNN model not found: {self.model_path}'
            )

        try:
            from rknnlite.api import RKNNLite
        except ImportError as error:
            raise RuntimeError(
                'RKNNLite is unavailable. '
                'Install the Rockchip RKNN Runtime on the robot.'
            ) from error

        self.rknn = RKNNLite()
        self.class_names = list(EXPECTED_CLASSES)

        print('[RKNN] Loading model:', self.model_path, flush=True)

        result = self.rknn.load_rknn(self.model_path)

        if result != 0:
            self.rknn.release()
            self.rknn = None

            raise RuntimeError(
                f'RKNN model loading failed: code {result}'
            )

        result = self.rknn.init_runtime()

        if result != 0:
            self.rknn.release()
            self.rknn = None

            raise RuntimeError(
                f'RKNN runtime initialization failed: code {result}'
            )

        print('[RKNN] Runtime initialized', flush=True)
        print('[RKNN] Classes:', self.class_names, flush=True)

    def preprocess(self, image):
        original_height, original_width = image.shape[:2]

        scale = min(
            self.image_size / original_width,
            self.image_size / original_height,
        )

        resized_width = int(round(original_width * scale))
        resized_height = int(round(original_height * scale))

        resized = cv2.resize(
            image,
            (resized_width, resized_height),
            interpolation=cv2.INTER_LINEAR,
        )

        pad_width = self.image_size - resized_width
        pad_height = self.image_size - resized_height

        left = int(round(pad_width / 2 - 0.1))
        right = pad_width - left
        top = int(round(pad_height / 2 - 0.1))
        bottom = pad_height - top

        padded = cv2.copyMakeBorder(
            resized,
            top,
            bottom,
            left,
            right,
            cv2.BORDER_CONSTANT,
            value=(114, 114, 114),
        )

        rgb = cv2.cvtColor(
            padded,
            cv2.COLOR_BGR2RGB,
        )

        input_tensor = np.expand_dims(rgb, axis=0)

        return input_tensor, scale, left, top

    def decode_outputs(
        self,
        outputs,
        original_shape,
        scale,
        pad_left,
        pad_top,
    ):
        if not outputs:
            raise RuntimeError(
                'RKNN inference returned no output tensors'
            )

        prediction = np.asarray(outputs[0])

        prediction = np.squeeze(prediction)

        if prediction.shape == (11, 8400):
            prediction = prediction.T
        elif prediction.shape != (8400, 11):
            raise RuntimeError(
                'Unexpected RKNN output shape: '
                f'{prediction.shape}; expected (1, 11, 8400)'
            )

        prediction = prediction.astype(np.float32)

        if not np.isfinite(prediction).all():
            raise RuntimeError(
                'RKNN output contains NaN or infinite values'
            )

        boxes = prediction[:, :4]
        class_scores = prediction[:, 4:11]

        class_ids = np.argmax(class_scores, axis=1)
        confidences = np.max(class_scores, axis=1)

        valid = confidences >= self.confidence

        boxes = boxes[valid]
        class_ids = class_ids[valid]
        confidences = confidences[valid]

        if len(boxes) == 0:
            return []

        center_x = boxes[:, 0]
        center_y = boxes[:, 1]
        width = boxes[:, 2]
        height = boxes[:, 3]

        x1 = center_x - width / 2
        y1 = center_y - height / 2
        x2 = center_x + width / 2
        y2 = center_y + height / 2

        original_height, original_width = original_shape

        detections = []

        for class_id in np.unique(class_ids):
            class_mask = class_ids == class_id

            class_boxes = []
            class_scores_filtered = []

            for index in np.where(class_mask)[0]:
                box_x1 = (x1[index] - pad_left) / scale
                box_y1 = (y1[index] - pad_top) / scale
                box_x2 = (x2[index] - pad_left) / scale
                box_y2 = (y2[index] - pad_top) / scale

                box_x1 = float(np.clip(box_x1, 0, original_width))
                box_y1 = float(np.clip(box_y1, 0, original_height))
                box_x2 = float(np.clip(box_x2, 0, original_width))
                box_y2 = float(np.clip(box_y2, 0, original_height))

                box_width = box_x2 - box_x1
                box_height = box_y2 - box_y1

                if box_width <= 0 or box_height <= 0:
                    continue

                class_boxes.append([
                    int(round(box_x1)),
                    int(round(box_y1)),
                    int(round(box_width)),
                    int(round(box_height)),
                ])

                class_scores_filtered.append(
                    float(confidences[index])
                )

            if not class_boxes:
                continue

            indices = cv2.dnn.NMSBoxes(
                class_boxes,
                class_scores_filtered,
                self.confidence,
                self.iou_threshold,
            )

            if len(indices) == 0:
                continue

            for local_index in np.asarray(indices).flatten():
                box_x, box_y, box_width, box_height = (
                    class_boxes[local_index]
                )

                score = class_scores_filtered[local_index]

                detections.append({
                    'class_id': int(class_id),
                    'class_name': self.class_names[int(class_id)],
                    'confidence': score,
                    'x1': box_x,
                    'y1': box_y,
                    'x2': box_x + box_width,
                    'y2': box_y + box_height,
                })

        detections.sort(
            key=lambda detection: detection['confidence'],
            reverse=True,
        )

        return detections[:self.max_detections]

    def annotate(self, image, detections):
        annotated = image.copy()

        for detection in detections:
            x1 = detection['x1']
            y1 = detection['y1']
            x2 = detection['x2']
            y2 = detection['y2']

            label = (
                f"{detection['class_name']} "
                f"{detection['confidence']:.2f}"
            )

            cv2.rectangle(
                annotated,
                (x1, y1),
                (x2, y2),
                (0, 255, 0),
                2,
            )

            cv2.putText(
                annotated,
                label,
                (x1, max(y1 - 8, 15)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2,
            )

        return annotated

    def predict(self, image):
        input_tensor, scale, pad_left, pad_top = (
            self.preprocess(image)
        )

        inference_start = time.perf_counter()

        outputs = self.rknn.inference(
            inputs=[input_tensor],
        )

        inference_time = time.perf_counter() - inference_start

        detections = self.decode_outputs(
            outputs=outputs,
            original_shape=image.shape[:2],
            scale=scale,
            pad_left=pad_left,
            pad_top=pad_top,
        )

        annotated_image = self.annotate(
            image,
            detections,
        )

        return detections, annotated_image, inference_time

    def close(self):
        if getattr(self, 'rknn', None) is not None:
            self.rknn.release()
            self.rknn = None

