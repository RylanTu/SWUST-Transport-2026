"""Print why square fiducials in one saved frame fail to decode."""
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vision'))
import fiducial_calibration as fid


def sampled_cells(warp, threshold):
    cells = np.zeros((6, 6), np.uint8)
    for row in range(6):
        for col in range(6):
            patch = warp[row*20+5:(row+1)*20-5, col*20+5:(col+1)*20-5]
            cells[row, col] = 1 if float(np.mean(patch)) < threshold else 0
    return cells


frame = cv2.imread(sys.argv[1])
gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
binary = cv2.adaptiveThreshold(cv2.GaussianBlur(gray, (3, 3), 0), 255,
                               cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                               cv2.THRESH_BINARY_INV, 31, 7)
contours, _ = cv2.findContours(binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
destination = np.array([[0, 0], [119, 0], [119, 119], [0, 119]], np.float32)
stats = dict(contours=len(contours), area=0, quad=0, shape=0, fixed=0, otsu=0)
rows = []
for contour in contours:
    area = abs(cv2.contourArea(contour))
    if area < 300:
        continue
    stats['area'] += 1
    polygon = cv2.approxPolyDP(contour, .035 * cv2.arcLength(contour, True), True)
    if len(polygon) != 4 or not cv2.isContourConvex(polygon):
        continue
    stats['quad'] += 1
    corners = fid._order_quad(polygon[:, 0, :])
    sides = [np.linalg.norm(corners[(i+1) % 4]-corners[i]) for i in range(4)]
    if min(sides) < 15 or max(sides) / min(sides) > 1.8:
        continue
    stats['shape'] += 1
    warp = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(corners, destination), (120, 120))
    fixed = fid.decode_matrix(sampled_cells(warp, 128))
    otsu_value, _ = cv2.threshold(warp, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    otsu = fid.decode_matrix(sampled_cells(warp, otsu_value))
    stats['fixed'] += fixed is not None
    stats['otsu'] += otsu is not None
    x, y, w, h = cv2.boundingRect(polygon)
    if fixed or otsu or 25 <= w <= 80:
        rows.append((x, y, w, h, round(float(np.min(warp))),
                     round(float(np.max(warp))), round(float(otsu_value)), fixed, otsu))

print(stats)
for row in sorted(rows, key=lambda item: (item[1], item[0])):
    print(row)
print('production', [tag['id'] for tag in fid.detect(frame)])
