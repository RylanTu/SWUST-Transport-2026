"""Find the middle printed ring used for station chassis alignment.

The 640x480 view and the 1920x1080 fine view come from the same full CSI
frame.  Detection runs at a common 640-pixel width; fine coordinates are
scaled back to the packet coordinate system used by the STM32.
"""

import json
import math
from itertools import combinations
from pathlib import Path

import cv2


DEFAULT_TARGET = (340.0, 140.0)
LEGACY_COARSE_TARGET = (316.0, 238.0)
LEGACY_FINE_TARGET = (955.0, 519.0)


def load_station_target(path=None):
    """Use the same saved 640x480 target as the raw-material calibration page."""
    location = Path(path or Path(__file__).with_name('raw_calibration_settings.json'))
    if not location.exists():
        return DEFAULT_TARGET
    data = json.loads(location.read_text(encoding='utf-8'))
    target = (float(data['center_u']), float(data['center_v']))
    if not all(math.isfinite(value) for value in target) or not (0 <= target[0] <= 639 and 0 <= target[1] <= 479):
        raise ValueError('invalid station target')
    return target


def fine_station_crop(frame, target=DEFAULT_TARGET):
    """Place the shared working-view target at the MCU's fine packet origin."""
    if frame.shape[:2] != (2464, 3264):
        raise ValueError('station sensor size')
    resized_width = round(3264 * 480 / 2464)
    left_pad = (640 - resized_width) // 2
    sensor_x = (target[0] - left_pad) * 3264 / resized_width
    sensor_y = target[1] * 2464 / 480
    left = round(sensor_x - LEGACY_FINE_TARGET[0])
    top = round(sensor_y - LEGACY_FINE_TARGET[1])
    if not (0 <= left <= 3264 - 1920 and 0 <= top <= 2464 - 1080):
        raise ValueError('station target outside fine view')
    return frame[top:top + 1080, left:left + 1920]


def coarse_packet_center(center, target=DEFAULT_TARGET):
    """Encode an actual circle centre for the unchanged STM32 coarse origin."""
    u = round(center[0] + LEGACY_COARSE_TARGET[0] - target[0])
    v = round(center[1] + LEGACY_COARSE_TARGET[1] - target[1])
    if not (0 <= u <= 9999 and 0 <= v <= 9999):
        raise ValueError('station packet coordinate')
    return u, v


def find_station_center(frame, fine=False, target=DEFAULT_TARGET):
    """Return the middle ring and candidates, or None when identity is unsafe.

    Coarse mode requires three approximately collinear and equally spaced
    rings.  This prevents a visible left/right ring from moving the chassis
    when the shadowed middle ring cannot be found.  Fine mode sees only the
    middle ring in its centre crop and accepts a candidate near its target.
    """
    expected_shape = (1080, 1920) if fine else (480, 640)
    if frame.shape[:2] != expected_shape:
        raise ValueError('station frame size')
    scale = 3 if fine else 1
    view = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA) if fine else frame
    gray = cv2.cvtColor(view, cv2.COLOR_BGR2GRAY)
    gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
    gray = cv2.GaussianBlur(gray, (9, 9), 2)
    found = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1.4,
                             minDist=100, param1=90, param2=34,
                             minRadius=28, maxRadius=68)
    if found is None:
        return None
    circles = sorted((tuple(float(value) for value in circle) for circle in found[0]),
                     key=lambda circle: circle[0])
    target = (LEGACY_FINE_TARGET[0] / scale, LEGACY_FINE_TARGET[1] / scale) if fine else target
    if fine:
        near = [circle for circle in circles
                if abs(circle[0] - target[0]) <= 100 and abs(circle[1] - target[1]) <= 100]
        if not near:
            return None
        center = min(near, key=lambda circle:
                     (circle[0] - target[0]) ** 2 + (circle[1] - target[1]) ** 2)
    else:
        triples = []
        for left, middle, right in combinations(circles, 3):
            first, second = middle[0] - left[0], right[0] - middle[0]
            if not (120 <= first <= 280 and 120 <= second <= 280):
                continue
            if abs(first - second) > 45 or max(left[1], middle[1], right[1]) - min(left[1], middle[1], right[1]) > 100:
                continue
            score = abs(first - second) + 2 * (max(left[1], middle[1], right[1]) - min(left[1], middle[1], right[1])) + 0.25 * abs(middle[0] - target[0])
            triples.append((score, (left, middle, right)))
        if not triples:
            return None
        _, selected = min(triples, key=lambda row: row[0])
        circles = list(selected)
        center = selected[1]
    result = dict(u=center[0] * scale, v=center[1] * scale, r=center[2] * scale,
                  circles=[(x * scale, y * scale, r * scale) for x, y, r in circles])
    if not fine:
        left, _, right = circles
        # Image y grows downwards.  The signed slope is transmitted to the
        # chassis, which closes the loop using both camera and IMU readings.
        result['line_angle_deg'] = math.degrees(
            math.atan2(right[1] - left[1], right[0] - left[0]))
    return result


def station_coarse_packet(center, target=DEFAULT_TARGET):
    """Nine legacy position digits plus a signed, tenth-degree ring-line angle."""
    u, v = coarse_packet_center((center['u'], center['v']), target)
    angle = float(center['line_angle_deg'])
    if not math.isfinite(angle):
        raise ValueError('station line angle')
    tenths = round(abs(angle) * 10)
    if tenths > 9999:
        raise ValueError('station line angle')
    return f'{u:04}{v:04}2A{"-" if angle < 0 else "+"}{tenths:04}'
