
"""Computer vision detector and ground projector for the finish line."""

import cv2
import numpy as np


class FinishProjector:
    """Convert camera pixels into ground coordinates."""

    SCALE = 200

    def __init__(self, camera_info):
        self.camera_xyz = (0.065, -0.00567, 0.103)
        self.camera_pitch = 0.20

        self.near = 0.12
        self.far = 0.88
        self.side = 0.68

        self.origin = np.rint([
            self.side * self.SCALE,
            self.far * self.SCALE,
        ]).astype(int)

        rows = round((self.far - self.near) * self.SCALE)
        cols = 2 * self.origin[0] + 1

        v, u = np.indices((rows, cols), dtype=np.float32)

        cx, cy, height = self.camera_xyz

        x = (self.origin[1] - v) / self.SCALE - cx
        y = (self.origin[0] - u) / self.SCALE - cy

        pitch = self.camera_pitch
        c, s = np.cos(pitch), np.sin(pitch)

        optical = np.stack(
            (-y, height * c - x * s, x * c + height * s),
            axis=-1,
        )

        matrix = np.asarray(
            camera_info.k,
            dtype=float,
        ).reshape(3, 3)

        distortion = np.asarray(
            camera_info.d,
            dtype=float,
        )

        uv, _ = cv2.projectPoints(
            optical.reshape(-1, 3),
            np.zeros(3),
            np.zeros(3),
            matrix,
            distortion,
        )

        self.map = uv.reshape(rows, cols, 2).astype(np.float32)

    def pixel_to_ground(self, pixel_x, pixel_y):
        """Return (forward, left) coordinates relative to robot axle."""

        pixel = np.array(
            [pixel_x, pixel_y],
            dtype=np.float32,
        )

        distances = np.linalg.norm(
            self.map - pixel,
            axis=2,
        )

        row, col = np.unravel_index(
            np.argmin(distances),
            distances.shape,
        )

        if distances[row, col] > 8.0:
            return None

        forward = self.far - row / self.SCALE
        left = self.side - col / self.SCALE

        return float(forward), float(left)


def detect_finish(image):
    """
    Detect the checkerboard finish marking.

    Returns:
        dict:
            score: classification accuracy from 0.0 to 1.0;
            line_points: points on the nearest (bottom) boundary.
    """

    if image is None:
        return {'score': 0.0, 'line_points': []}

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape

    enhanced = cv2.createCLAHE(
        2.0,
        (8, 8),
    ).apply(gray)

    grad_y = np.abs(
        cv2.Sobel(
            enhanced,
            cv2.CV_32F,
            0,
            1,
            ksize=3,
        )
    )

    x_values = np.arange(
        40,
        width - 40,
        4,
    )

    slopes = np.arange(
        -0.15,
        0.151,
        0.0025,
    )

    def find_line(y_min, y_max):
        y_values = np.arange(
            y_min,
            y_max + 1,
        )

        candidates = [
            (y, slope)
            for slope in slopes
            for y in y_values
        ]

        y0 = np.array(
            [item[0] for item in candidates],
            dtype=np.float32,
        )

        slope_values = np.array(
            [item[1] for item in candidates],
            dtype=np.float32,
        )

        ys = np.rint(
            y0[:, None]
            + slope_values[:, None]
            * (x_values[None, :] - width / 2)
        ).astype(int)

        valid = (
            (ys >= 0)
            & (ys < height)
        )

        ys = np.clip(
            ys,
            0,
            height - 1,
        )

        values = grad_y[
            ys,
            x_values[None, :],
        ]

        values = np.where(
            valid,
            values,
            0.0,
        )

        scores = values.mean(axis=1)
        best = int(np.argmax(scores))

        return (
            float(scores[best]),
            float(y0[best]),
            float(slope_values[best]),
        )

    top = find_line(230, 250)
    middle = find_line(248, 270)
    bottom = find_line(275, 295)

    def line_y(line, x):
        _, y0, slope = line

        return int(round(
            y0 + slope * (x - width / 2)
        ))

    top_y = line_y(top, width // 2)
    middle_y = line_y(middle, width // 2)
    bottom_y = line_y(bottom, width // 2)

    if not (
        middle_y > top_y
        and bottom_y > middle_y
    ):
        return {
            'score': 0.0,
            'line_points': [],
        }

    src = np.float32([
        [190, line_y(top, 190)],
        [436, line_y(top, 436)],
        [550, line_y(bottom, 550)],
        [55, line_y(bottom, 55)],
    ])

    dst = np.float32([
        [0, 0],
        [999, 0],
        [999, 199],
        [0, 199],
    ])

    perspective = cv2.getPerspectiveTransform(
        src,
        dst,
    )

    rectified = cv2.warpPerspective(
        gray,
        perspective,
        (1000, 200),
    )

    means = np.zeros(
        (2, 10),
        dtype=np.float32,
    )

    for row in range(2):
        for col in range(10):
            x1 = col * 100 + 30
            x2 = col * 100 + 70
            y1 = row * 100 + 30
            y2 = row * 100 + 70

            means[row, col] = rectified[
                y1:y2,
                x1:x2,
            ].mean()

    expected = np.array([
        [
            1 if (row + col) % 2 == 0 else 0
            for col in range(10)
        ]
        for row in range(2)
    ])

    predicted = (
        means > means.mean()
    ).astype(int)

    correct = int(
        np.sum(predicted == expected)
    )

    sample_x = np.linspace(
        120,
        width - 120,
        9,
        dtype=int,
    )

    line_points = [
        (
            int(x),
            line_y(bottom, int(x)),
        )
        for x in sample_x
    ]

    return {
        'score': correct / 20.0,
        'line_points': line_points,
    }

