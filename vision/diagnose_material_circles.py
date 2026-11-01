"""离线输出一张网页保存图的检测证据，不操作硬件。"""

import argparse
from urllib.request import urlopen

import cv2
import numpy as np

from recognition import COLOR_CALIBRATION, color_mask


def inspect(url):
    image = np.frombuffer(
        urlopen(url.rstrip("/") + "/snapshot.jpg", timeout=8).read(), np.uint8
    )
    frame = cv2.imdecode(image, cv2.IMREAD_COLOR)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (9, 9), 2, 2)
    circles = cv2.HoughCircles(
        gray, cv2.HOUGH_GRADIENT, 1, 8, param1=25, param2=25, minRadius=18, maxRadius=65
    )
    print(
        "frame",
        frame.shape,
        "hough",
        0 if circles is None else len(circles[0]),
        "red_ranges",
        COLOR_CALIBRATION.ranges("material")["1"],
    )
    if circles is None:
        return
    edge_distance = cv2.distanceTransform(255 - cv2.Canny(gray, 5, 15), cv2.DIST_L2, 3)
    angles = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    masks = {
        str(code): color_mask(hsv, code, "material")
        for code in COLOR_CALIBRATION.ranges("material")
    }
    rows = []
    for u, v, r in circles[0]:
        xs = np.round(float(u) + float(r) * np.cos(angles)).astype(int)
        ys = np.round(float(v) + float(r) * np.sin(angles)).astype(int)
        inside = (xs >= 0) & (xs < gray.shape[1]) & (ys >= 0) & (ys < gray.shape[0])
        if np.mean(inside) < 0.9:
            continue
        support = float(np.mean(edge_distance[ys[inside], xs[inside]] < 2.5))
        face = np.zeros(gray.shape, np.uint8)
        cv2.circle(
            face, (round(float(u)), round(float(v))), round(float(r) * 0.85), 255, -1
        )
        area = max(1, cv2.countNonZero(face))
        scores = {
            code: cv2.countNonZero(cv2.bitwise_and(mask, face)) / float(area)
            for code, mask in masks.items()
        }
        ring = np.zeros(gray.shape, np.uint8)
        cv2.circle(
            ring, (round(float(u)), round(float(v))), round(float(r) * 1.16), 255, -1
        )
        cv2.circle(
            ring, (round(float(u)), round(float(v))), round(float(r) * 1.02), 0, -1
        )
        red_ring = cv2.bitwise_and(masks["1"], ring)
        rows.append(
            (
                float(u),
                float(v),
                float(r),
                support,
                scores["1"],
                max(scores, key=scores.get),
                float(np.median(hsv[:, :, 2][face > 0])),
                float(np.percentile(hsv[:, :, 2][ring > 0], 25)),
                cv2.countNonZero(red_ring) / max(1, cv2.countNonZero(ring)),
                (
                    float(np.percentile(hsv[:, :, 2][red_ring > 0], 25))
                    if cv2.countNonZero(red_ring)
                    else 0.0
                ),
            )
        )
    for row in sorted(
        rows, key=lambda item: (item[0] - 355) ** 2 + (item[1] - 390) ** 2
    )[:20]:
        print(
            "u=%.1f v=%.1f r=%.1f edge=%.2f red=%.2f best=%s faceV=%.0f ringV25=%.0f redRing=%.2f redRingV25=%.0f"
            % row
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("url")
    args = parser.parse_args()
    inspect(args.url)
