"""Find the middle printed ring used for station chassis alignment.

Candidates are located in a 640-pixel view, while concentric edge fits use
native capture pixels. The 640x480 coarse packet and 1920x1080 fine packet
retain the MCU's existing origins after lens correction.
"""

import json
import math
from itertools import combinations
from pathlib import Path

import cv2
import numpy as np


DEFAULT_TARGET = (340.0, 140.0)
LEGACY_COARSE_TARGET = (316.0, 238.0)
LEGACY_FINE_TARGET = (955.0, 519.0)
_undistort_key = None
_undistort_maps = None


def station_undistort(frame, matrix, distortion):
    """Correct native pixels using intrinsics calibrated in the 640x480 view.

    Scale the intrinsics, including the working view's padding/crop offset.
    Keep the original capture resolution so refinement never uses enlarged
    working pixels. Camera intrinsics are reusable across arm yaw positions;
    a ground homography for another yaw is deliberately not reused here.
    """
    global _undistort_key, _undistort_maps
    height, width = frame.shape[:2]
    matrix = np.asarray(matrix, dtype=np.float64)
    distortion = np.asarray(distortion, dtype=np.float64)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or not np.isfinite(distortion).all()
            or matrix[0, 0] <= 0 or matrix[1, 1] <= 0):
        raise ValueError('station camera calibration')
    if (height, width) == (2464, 3264):
        sx,sy=3264/636,2464/480
        transform = np.array([[sx, 0, (sx-1)/2-2*sx],
                              [0, sy, (sy-1)/2], [0, 0, 1]])
    elif (height, width) == (1080, 1920):
        # working_frame crops 240 pixels from each side, then scales by 1/2.25.
        transform = np.array([[2.25, 0, 240+(2.25-1)/2],
                              [0, 2.25, (2.25-1)/2], [0, 0, 1]])
    elif (height, width) == (480, 640):
        transform = np.eye(3)
    else:
        raise ValueError('station sensor size')
    native_matrix = transform @ matrix
    key = (height, width, native_matrix.tobytes(), distortion.tobytes())
    if key != _undistort_key:
        _undistort_maps = cv2.initUndistortRectifyMap(
            native_matrix, distortion, None, native_matrix,
            (width, height), cv2.CV_16SC2)
        _undistort_key = key
    return cv2.remap(frame, *_undistort_maps, cv2.INTER_LINEAR)


def refine_ring_center(frame, circle):
    """Keep clean native edges; retry textured laminate with scaled blur."""
    fitted,accepted=_refine_ring_center(frame,circle)
    if not accepted and circle[2]>90:
        return _refine_ring_center(frame,circle,smooth_texture=True)
    return fitted,accepted


def _refine_ring_center(frame, circle, smooth_texture=False):
    """Fit exposed concentric ground edges in a native-resolution ROI.
    A single disc outline is insufficient evidence of a printed ground ring.
    Ellipses accommodate moderate obliquity and partial occlusion.
    This estimates the image centre; it does not replace a ground-plane map.
    """
    u, v, radius = circle
    height, width = frame.shape[:2]
    margin = int(math.ceil(radius * 1.65 + 8))
    left, top = max(0, int(u) - margin), max(0, int(v) - margin)
    right, bottom = min(width, int(u) + margin + 1), min(height, int(v) + margin + 1)
    gray = cv2.cvtColor(frame[top:bottom, left:right], cv2.COLOR_BGR2GRAY)
    # Native captures show the laminate's fine weave, which splits printed
    # rings into many short contours. A fixed three-pixel blur suppressed it
    # only in the 640 view. Scale smoothing with ring size without resizing
    # the pixels used for the ellipse fit; retain the low-resolution path.
    sigma=max(.7,radius/60*.5) if smooth_texture else .7
    kernel=max(3,int(math.ceil(6*sigma))|1) if smooth_texture else 3
    edges = cv2.Canny(cv2.GaussianBlur(gray, (kernel, kernel), sigma), 20, 70)
    if not smooth_texture and radius>90 and np.count_nonzero(edges)>edges.size*.04:
        # Dense laminate texture is identifiable before constructing thousands
        # of short contours. Suppress it early to keep serial replies timely.
        sigma=max(.7,radius/60)
        kernel=max(3,int(math.ceil(6*sigma))|1)
        edges=cv2.Canny(cv2.GaussianBlur(gray,(kernel,kernel),sigma),10,35)
    contours = list(cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2])
    intact_contour_count = len(contours)
    # Occluded arcs become closed Canny contours with artificial end caps.
    # Separate radial bands so those caps do not pull the ellipse centre.
    ey, ex = np.nonzero(edges)
    distances = np.hypot(ex-(u-left), ey-(v-top))
    valid = (distances >= radius*0.45) & (distances <= radius*1.6)
    bins = np.bincount(np.round(distances[valid]).astype(int),
                       minlength=int(radius*1.6)+3).astype(float)
    smooth = np.convolve(bins, np.ones(3)/3, mode='same')
    peaks = [i for i in range(1, len(smooth)-1)
             if smooth[i] >= smooth[i-1] and smooth[i] > smooth[i+1] and smooth[i] > 5]
    selected_peaks = []
    for peak in sorted(peaks, key=lambda i: smooth[i], reverse=True):
        if any(abs(peak-other) < max(3, radius*0.04) for other in selected_peaks):
            continue
        selected_peaks.append(peak)
        band = valid & (np.abs(distances-peak) <= max(2, radius*0.025))
        if np.count_nonzero(band) >= 40:
            contours.append(np.column_stack((ex[band], ey[band])).astype(np.float32)[:, None, :])
        if len(selected_peaks) == 8:
            break
    fits = []
    for index, contour in enumerate(contours):
        # Prefer intact contours for oblique rings. Circular radial bands are
        # only an occlusion fallback, not an override for good ellipse fits.
        if index == intact_contour_count and any(
                math.hypot(a[0]-b[0], a[1]-b[1]) <= max(2, radius*0.025)
                and abs(a[3]-b[3]) >= max(4, radius*0.12)
                for a, b in combinations(fits, 2)):
            break
        if len(contour) < 40:
            continue
        (cx, cy), (ew, eh), angle = cv2.fitEllipse(contour)
        if min(ew, eh) <= 0 or min(ew, eh) / max(ew, eh) < 0.6:
            continue
        fitted_radius = math.sqrt(ew * eh) / 2
        if not (0.45 * radius <= fitted_radius <= 1.6 * radius):
            continue
        if math.hypot(cx + left - u, cy + top - v) > max(4, radius * 0.1):
            continue
        points = contour[:, 0, :].astype(float) - (cx, cy)
        theta = math.radians(angle)
        x = (points[:, 0] * math.cos(theta) + points[:, 1] * math.sin(theta)) / (ew / 2)
        y = (-points[:, 0] * math.sin(theta) + points[:, 1] * math.cos(theta)) / (eh / 2)
        sectors = (np.floor((np.arctan2(y, x) + np.pi) * 16 / (2 * np.pi)).astype(int) % 16)
        residual = float(np.sqrt(np.mean((np.hypot(x, y) - 1) ** 2)) * fitted_radius)
        if len(np.unique(sectors)) < 10 or residual > max(1.5, radius * 0.012):
            continue
        fits.append((cx + left, cy + top, len(contour), fitted_radius))
    if len(fits) < 2:
        return circle, False
    fits = np.asarray(fits)
    tolerance = max(2, radius * 0.025)
    clusters = [np.hypot(fits[:, 0] - x, fits[:, 1] - y) <= tolerance for x, y in fits[:, :2]]
    # Canny produces two contours even around a single material top. Require
    # separated concentric radii, not just two contours of the same outline.
    clusters = [mask for mask in clusters if np.count_nonzero(mask) >= 2
                and np.ptp(fits[mask, 3]) >= max(4, radius * 0.12)]
    if not clusters:
        return circle, False
    chosen = max(clusters, key=lambda mask: (float(fits[mask, 3].max()),
                                           float(fits[mask, 2].sum())))
    # Inner outlines may belong to a raised block. Use the exposed outer
    # edges for the actual centre, after validating the concentric family.
    outer = chosen & (fits[:, 3] >= fits[chosen, 3].max() * 0.85)
    center = np.average(fits[outer, :2], axis=0, weights=fits[outer, 2])
    return (float(center[0]), float(center[1]), radius), True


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
    sensor_x = (target[0] - left_pad + 0.5) * 3264 / resized_width - 0.5
    sensor_y = (target[1] + 0.5) * 2464 / 480 - 0.5
    left = round(sensor_x - LEGACY_FINE_TARGET[0])
    top = round(sensor_y - LEGACY_FINE_TARGET[1])
    if not (0 <= left <= 3264 - 1920 and 0 <= top <= 2464 - 1080):
        raise ValueError('station target outside fine view')
    return frame[top:top + 1080, left:left + 1920]


def coarse_packet_center(center, target=DEFAULT_TARGET):
    """Encode an actual circle centre for the unchanged STM32 coarse origin."""
    # Older Jetson NumPy returns numpy.float64 from round(np.float64).
    # Explicit integer conversion keeps each protocol field exactly 4 digits.
    u = int(round(float(center[0]) + LEGACY_COARSE_TARGET[0] - target[0]))
    v = int(round(float(center[1]) + LEGACY_COARSE_TARGET[1] - target[1]))
    if not (0 <= u <= 9999 and 0 <= v <= 9999):
        raise ValueError('station packet coordinate')
    return u, v


def find_station_center(frame, fine=False, target=DEFAULT_TARGET, previous=None):
    """Locate in a small view, then fit edges at the capture's native resolution.

    Fine packets remain in the 1920x1080 crop coordinates. Coarse packets
    remain in the shared 640x480 view, even when refined on 3264x2464 pixels.
    """
    shape = frame.shape[:2]
    if fine:
        if shape != (1080, 1920):
            raise ValueError('station frame size')
        view = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)
        sx = sy = 3.0
        pad = 0
        target = ((LEGACY_FINE_TARGET[0]+0.5)/sx-0.5,
                  (LEGACY_FINE_TARGET[1]+0.5)/sy-0.5)
    elif shape == (2464, 3264):
        view = cv2.copyMakeBorder(cv2.resize(frame, (636, 480), interpolation=cv2.INTER_AREA),
                                 0, 0, 2, 2, cv2.BORDER_CONSTANT)
        sx, sy, pad = 3264 / 636, 2464 / 480, 2
    elif shape == (480, 640):
        view = frame
        sx = sy = 1.0
        pad = 0
    else:
        raise ValueError('station frame size')
    gray = cv2.cvtColor(view, cv2.COLOR_BGR2GRAY)
    gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
    gray = cv2.GaussianBlur(gray, (9, 9), 2)
    def detect(image, offset=(0, 0)):
        candidates = []
        # Search large outer rings separately: a strong material top must not
        # suppress the ground ring through Hough's minimum-centre distance.
        for minimum, maximum in ((45, 80), (28, 68)):
            found = cv2.HoughCircles(image, cv2.HOUGH_GRADIENT, dp=1.4,
                                     minDist=100, param1=90, param2=34,
                                     minRadius=minimum, maxRadius=maximum)
            if found is not None:
                candidates.extend((float(x)+offset[0], float(y)+offset[1], float(r))
                                  for x, y, r in found[0][:16])
        return candidates
    circles = []
    if fine and previous is not None:
        x, y = (previous[0]+0.5)/sx-0.5, (previous[1]+0.5)/sy-0.5
        left, top = max(0, int(x)-110), max(0, int(y)-110)
        right, bottom = min(gray.shape[1], int(x)+111), min(gray.shape[0], int(y)+111)
        if right > left and bottom > top:
            circles = detect(gray[top:bottom, left:right], (left, top))
    if not circles:
        circles = detect(gray)
    if not circles:
        return None
    refined_count = 0
    refined = []
    for x, y, r in circles:
        native = ((x-pad+0.5)*sx-0.5, (y+0.5)*sy-0.5, r*(sx+sy)/2)
        fitted, accepted = refine_ring_center(frame, native)
        if not accepted:
            continue
        # The two searches can find the same concentric family. Keep its
        # outer-radius candidate without manufacturing a three-ring line.
        point = ((fitted[0]+0.5)/sx-0.5+pad, (fitted[1]+0.5)/sy-0.5, r)
        duplicate = next((i for i, row in enumerate(refined)
                          if math.hypot(point[0]-row[0], point[1]-row[1]) < 20), None)
        if duplicate is not None:
            if r > refined[duplicate][2]:
                refined[duplicate] = point
            continue
        refined_count += 1
        refined.append(point)
    circles = sorted(refined, key=lambda row: row[0])
    if not circles:
        return None
    if fine:
        near = [circle for circle in circles
                if abs(circle[0]-target[0]) <= 100 and abs(circle[1]-target[1]) <= 100]
        if not near:
            return None
        anchor = ((previous[0]+0.5)/sx-0.5, (previous[1]+0.5)/sy-0.5) if previous is not None else target
        center = min(near, key=lambda row: (row[0]-anchor[0])**2+(row[1]-anchor[1])**2)
    else:
        triples = []
        for left, middle, right in combinations(circles, 3):
            first = math.hypot(middle[0]-left[0], middle[1]-left[1])
            second = math.hypot(right[0]-middle[0], right[1]-middle[1])
            if not (120 <= first <= 280 and 120 <= second <= 280):
                continue
            if abs(first-second) > 45 or max(left[2],middle[2],right[2])/min(left[2],middle[2],right[2]) > 1.9:
                continue
            points = np.array([left[:2], middle[:2], right[:2]], dtype=np.float32)
            vx, vy, cx, cy = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
            if vx < 0:
                vx, vy = -vx, -vy
            residual = np.abs((points[:, 0]-cx)*vy-(points[:, 1]-cy)*vx)
            if float(residual.max()) > max(6, 0.04*(first+second)/2):
                continue
            angle = math.degrees(math.atan2(float(vy), float(vx)))
            if abs(angle) > 20:
                continue
            score = abs(first-second)+4*float(residual.sum())+0.25*abs(middle[0]-target[0])
            triples.append((score, (left, middle, right), angle))
        if not triples:
            return None
        _, selected, angle = min(triples, key=lambda row: row[0])
        circles = list(selected)
        center = selected[1]
    # Full sensor coarse detections are converted back into working coordinates;
    # fine detections are encoded in native crop pixels without a resize fit.
    scale = 3.0 if fine else 1.0
    result = dict(u=(center[0]+0.5)*scale-0.5, v=(center[1]+0.5)*scale-0.5, r=center[2]*scale,
                  refined_candidates=refined_count,
                  circles=[((x+0.5)*scale-0.5, (y+0.5)*scale-0.5, r*scale) for x, y, r in circles])
    if not fine:
        result['line_angle_deg'] = angle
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
    return f'{u:04d}{v:04d}2A{"-" if angle < 0 else "+"}{tenths:04d}'
