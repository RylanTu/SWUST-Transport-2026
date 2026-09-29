import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'vision'))
from recognition import color_mask

frame = cv2.imread(sys.argv[1])
hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (9, 9), 2, 2)
edges = cv2.distanceTransform(255-cv2.Canny(gray, 5, 15), cv2.DIST_L2, 3)
red = color_mask(hsv, '1', 'material')
angles = np.linspace(0, 2*np.pi, 72, endpoint=False)
for threshold in (25, 20, 15):
    circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, 8,
                              param1=25, param2=threshold,
                              minRadius=18, maxRadius=65)
    print('threshold', threshold)
    if circles is None:
        continue
    for u, v, r in circles[0]:
        if not (300 < u < 420 and 320 < v < 470):
            continue
        xs = np.round(u+r*np.cos(angles)).astype(int)
        ys = np.round(v+r*np.sin(angles)).astype(int)
        inside = (xs >= 0) & (xs < gray.shape[1]) & (ys >= 0) & (ys < gray.shape[0])
        support = np.mean(edges[ys[inside], xs[inside]] < 2.5)
        face = np.zeros(gray.shape, np.uint8)
        cv2.circle(face, (round(float(u)), round(float(v))), round(float(r)*.85), 255, -1)
        ring = np.zeros(gray.shape, np.uint8)
        cv2.circle(ring, (round(float(u)), round(float(v))), round(float(r)*1.22), 255, -1)
        cv2.circle(ring, (round(float(u)), round(float(v))), round(float(r)*1.02), 0, -1)
        coverage = cv2.countNonZero(cv2.bitwise_and(red, face))/max(1, cv2.countNonZero(face))
        outside = cv2.countNonZero(cv2.bitwise_and(red, ring))/max(1, cv2.countNonZero(ring))
        print(f'{u:.1f} {v:.1f} r={r:.1f} support={support:.2f} red={coverage:.2f} outside={outside:.2f}')
