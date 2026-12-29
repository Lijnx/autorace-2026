"""Find bright lamps inside a dark housing above the road."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


class TrafficLightDetector:
    """Detect the lit color, including lamps too small for YOLO."""

    def detect(self, image):
        """Return one unambiguous lamp or None."""
        if image is None or image.size == 0:
            return None

        height, width = image.shape[:2]

        upper = cv2.cvtColor(image[:height//2], cv2.COLOR_BGR2HSV)
        hue, sat, value = cv2.split(upper)
        # A physical red/amber LED can have a nearly white, clipped centre.
        # Only extend the warm mask; weak green reflections must never start us.
        warm = ((hue <= 32) | (hue >= 164)) & (sat >= 24) & (value >= 165)
        green = (hue >= 40) & (hue <= 89) & (sat >= 80) & (value >= 155)
        mask = (warm | green).astype('uint8')
        scale = width / 640
        matches = []
        for x, y, w, h, area in cv2.connectedComponentsWithStats(mask)[2][1:]:
            small = area < 5*scale**2
            if (not 4*scale**2 <= area <= 400*scale**2
                    or not .17*height < y < .47*height or abs(x-width/2) < .09*width):
                continue
            elongated = not .48 < w/h < 2
            if elongated:
                # Boot 129: a 4x2 red LED. Adapt the compact spot and coloured
                # rim test from autorace-team 97c1b6d, start_brake.lamp_color.
                if (not .3 <= w/h <= 3.2 or min(w, h) < 2 or area > 110*scale**2
                        or value[y:y+h, x:x+w].max() < 240):
                    continue
                rim = np.s_[y-2:y+h+2, max(0, x-2):x+w+2]
                hues = hue[rim][(sat[rim] >= 85) & (value[rim] >= 100)]
                if np.count_nonzero((hues <= 12) | (hues >= 165)) < max(4, .6*len(hues)):
                    continue
            r = max(round(6*scale), w)
            patch = value[max(0, y-r):y+h+r, max(0, x-r):x+w+r]
            pixels = mask[y:y+h, x:x+w] > 0
            brightness = value[y:y+h, x:x+w]
            colors = hue[y:y+h, x:x+w][pixels]
            color = np.median(np.where(colors >= 164, 0, colors))
            if elongated and color >= 8:
                continue
            if brightness[pixels].max() < 230:
                # Boot 126: the green rim surrounds a clipped, nearly white
                # LED core. Measure the core only inside the ring (as in
                # autorace-team 97c1b6d, start_brake.lamp_color).
                if (small or color < 40 or min(w, h) < 3 or np.mean(patch < 105) <= .73
                        or not np.all((colors >= 40) & (colors <= 89))):
                    continue
                core = (brightness >= 240) & (sat[y:y+h, x:x+w] < 80)
                inside = (pixels.cumsum(axis=0) > 0) & (pixels[::-1].cumsum(axis=0)[::-1] > 0)
                inside &= (pixels.cumsum(axis=1) > 0) & (pixels[:, ::-1].cumsum(axis=1)[:, ::-1] > 0)
                if np.count_nonzero(core & inside) < 2:
                    continue
            # Boot 121: the bright red core is only 2x2 at 640x480. Keep the
            # existing minimum for green, amber and weakly coloured reflections.
            if small and (color >= 8 or min(w, h) < 2*scale
                          or np.median(sat[y:y+h, x:x+w][pixels]) < 50):
                continue
            if np.mean(patch < 105) > (.58 if color >= 40 else .73):
                matches.append((x, y, w, h, area, color))
        if len(matches) != 1:
            return None
        x, y, w, h, area, hue = matches[0]
        class_id = 0 if hue < 8 else 1 if hue <= 32 else 2
        bright_count = int(area)
        x1, y1, x2, y2 = x, y, x+w, y+h

        # Provisional heuristic score, not a calibrated probability.
        confidence = min(
            0.95,
            0.5 + bright_count / 50.0,
        )

        return {
            'class_id': class_id,
            'class_name': 'traffic_light_' + ('red', 'yellow', 'green')[class_id],
            'confidence': confidence,
            'bright_pixels': bright_count,
            'x1': float(x1),
            'y1': float(y1),
            'x2': float(x2),
            'y2': float(y2),
        }

    def annotate(self, image, detection):
        """Draw the traffic light ROI and detection result."""
        annotated = image.copy()

        if detection is None:
            return annotated

        # OpenCV rectangle requires integer coordinates.
        x1 = int(round(detection['x1']))
        y1 = int(round(detection['y1']))
        x2 = int(round(detection['x2']))
        y2 = int(round(detection['y2']))

        cv2.rectangle(
            annotated,
            (x1, y1),
            (x2, y2),
            (0, 255, 0),
            2,
        )

        label = (
            f"{detection['class_name']} "
            f"{detection['bright_pixels']} px"
        )

        cv2.putText(
            annotated,
            label,
            (x1, max(20, y1 - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2,
        )

        return annotated


@dataclass(frozen=True)
class Lamp:
    color: int
    x: int
    y: int
    w: int
    h: int
    area: int

    def distance(self, other):
        return math.hypot(self.x-other.x + (self.w-other.w)/2,
                          self.y-other.y + (self.h-other.h)/2)

    def same_housing(self, other):
        return self.distance(other) <= 6*max(self.w, self.h, other.w, other.h)


class StartLightDetector(TrafficLightDetector):
    """Physical LEDs: adapt lamp_color, lit_lamps and SignalWatch from
    Eugen2255/autorace-team 97c1b6d, autorace_lane/autorace_lane/start_brake.py.
    A new instance is created for each race, after the operator places the car.
    """

    def __init__(self):
        self.anchor = None
        self.candidate = None

    @staticmethod
    def lamps(image):
        height, width = image.shape[:2]
        top, bottom = int(.17*height), int(.56*height)
        # A clipped white centre can split the coloured rim into two components.
        # Find the bright core first, looking across the full width of the frame.
        hsv = cv2.cvtColor(image[top:bottom], cv2.COLOR_BGR2HSV)
        value = hsv[:, :, 2]
        spots = cv2.connectedComponentsWithStats((value >= 200).astype('uint8'))[2]
        for stats in spots[1:]:
            x, y, w, h, area = map(int, stats)
            if not (2 <= area <= 110*width*height/(640*480) and .3 <= w/h <= 3.2):
                continue
            u, v = x+w, y+h
            if x < 4 or y < 4 or u+4 > width or v+4 > len(value) or value[y:v, x:u].max() < 240:
                continue
            sides = (value[y-4:y-2, x-2:u+2], value[v+2:v+4, x-2:u+2],
                     value[y-2:v+2, x-4:x-2], value[y-2:v+2, u+2:u+4])
            if any(np.median(side) > 150 for side in sides):
                continue
            hue, sat, bright = cv2.split(hsv[y-2:v+2, x-2:u+2])
            hues = hue[(sat >= 85) & (bright >= 100)]
            colors = ((hues <= 12) | (hues >= 165), (hues >= 13) & (hues <= 40),
                      (hues >= 50) & (hues <= 95))
            for color, mask in enumerate(colors):
                if np.count_nonzero(mask) >= max(4, .6*len(hues)):
                    yield Lamp(color, x, top+y, w, h, area)
                    break

    def detect(self, image):
        if image is None or not image.size:
            return None
        lamps = list(self.lamps(image))
        if self.anchor is not None:
            lamps = [lamp for lamp in lamps if self.anchor.same_housing(lamp)]
        stops = [lamp for lamp in lamps if lamp.color != 2]
        if stops:
            if self.anchor is None and len(stops) != 1:
                self.candidate = None
                return None
            lamp = min(stops, key=self.anchor.distance) if self.anchor else stops[0]
            if self.anchor is None and lamp.color == 0:
                # Don't lock a whole race to a reflection in the first frame.
                if self.candidate and self.candidate.same_housing(lamp):
                    self.anchor = lamp
                self.candidate = lamp
        else:
            self.candidate = None
            if len(lamps) != 1:
                return None
            # A standalone green can be reported during passive diagnosis.
            # The physical mission requires confirmed red before it can start.
            lamp = lamps[0]
        return dict(class_id=lamp.color,
                    class_name='traffic_light_'+('red', 'yellow', 'green')[lamp.color],
                    confidence=min(.95, .5+lamp.area/50.), bright_pixels=lamp.area,
                    x1=float(lamp.x), y1=float(lamp.y),
                    x2=float(lamp.x+lamp.w), y2=float(lamp.y+lamp.h))
