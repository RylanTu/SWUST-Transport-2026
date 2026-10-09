"""Colour-guided search and conservative subpixel circle refinement.

All coordinates refer to the caller's undistorted working image. Neither
search cropping nor refinement changes its origin or height mapping.
"""
import cv2
import numpy as np

_map_key = None
_maps = None


def material_color_mask(hsv, code, bands):
    """Allow bounded shading/desaturation without crossing saved hue bands.

    Peripheral shading and reflections reduce V/S. Only lower those bounds;
    do not expand hue or the black preset. The legacy yellow upper
    S/V caps are corrected; user-defined custom upper bounds are retained. This mask is
    shared by colour-guided search and top validation, with geometry and
    colour dominance still required before any coordinate is sent.
    Saved calibration samples and ring thresholds remain unchanged.
    """
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in bands:
        lower = np.array(low, dtype=np.uint8)
        if str(code) != '5':
            lower[1] = max(min(int(low[1]), 20), round(int(low[1]) * .6))
            lower[2] = max(min(int(low[2]), 25), round(int(low[2]) * .65))
        upper = np.array(high, dtype=np.uint8)
        # The legacy yellow preset clipped bright/saturated real yellow tops.
        # Correct that exact preset only; custom bands and hue remain intact.
        if str(code) == '2' and tuple(low) == (20, 90, 90) and tuple(high) == (30, 150, 175):
            upper[1:] = 255
        mask |= cv2.inRange(hsv, lower, upper)
    return mask


def undistort_maps(matrix, distortion):
    global _map_key, _maps
    key = (matrix.shape, matrix.tobytes(), distortion.shape, distortion.tobytes())
    if key != _map_key:
        _maps = cv2.initUndistortRectifyMap(
            matrix, distortion, None, matrix, (640, 480), cv2.CV_16SC2)
        _map_key = key
    return _maps


def refine_centers(frame, rows):
    """Fit a full, nearby edge circle; retain Hough on ambiguous/partial edges."""
    output = []
    height, width = frame.shape[:2]
    for original in rows:
        row = dict(original)
        u, v, radius = (float(row[name]) for name in ('u', 'v', 'r'))
        margin = int(np.ceil(radius + 7))
        left, top = max(0, int(u)-margin), max(0, int(v)-margin)
        right, bottom = min(width, int(u)+margin+1), min(height, int(v)+margin+1)
        gray = cv2.cvtColor(frame[top:bottom, left:right], cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 1)
        ys, xs = np.nonzero(cv2.Canny(gray, 15, 40))
        x, y = xs.astype(float)+left-u, ys.astype(float)+top-v
        chosen = np.abs(np.hypot(x, y)-radius) < 3.5
        x, y = x[chosen], y[chosen]
        if len(x) < 40:
            output.append(row)
            continue
        # Twelve occupied angular sectors avoid fitting a short side-wall arc.
        sectors = np.floor((np.arctan2(y, x)+np.pi)*16/(2*np.pi)).astype(int)%16
        if len(np.unique(sectors)) < 12:
            output.append(row)
            continue
        fit = None
        for _ in range(2):
            fit = np.linalg.lstsq(np.column_stack((2*x, 2*y, np.ones(len(x)))),
                                  x*x+y*y, rcond=1e-12)[0]
            squared = fit[2]+fit[0]**2+fit[1]**2
            if squared <= 0:
                fit = None
                break
            fitted_radius = np.sqrt(squared)
            residual = np.abs(np.hypot(x-fit[0], y-fit[1])-fitted_radius)
            keep = residual < 1.5
            if np.count_nonzero(keep) < 40:
                fit = None
                break
            x, y = x[keep], y[keep]
        if fit is not None:
            sectors = np.floor((np.arctan2(y-fit[1], x-fit[0])+np.pi)*16/(2*np.pi)).astype(int)%16
            if (len(np.unique(sectors)) >= 12 and
                    np.hypot(fit[0], fit[1]) <= 2 and
                    abs(fitted_radius-radius) <= 2.5 and
                    np.sqrt(np.mean((np.hypot(x-fit[0], y-fit[1])-fitted_radius)**2)) <= 1):
                # Keep the validated Hough radius; refine only the centre.
                row['u'], row['v'] = u+float(fit[0]), v+float(fit[1])
                row['refined'] = True
        output.append(row)
    return output


def target_circles(frame, color, detector, mask_fn, expected_radius=None,
                   previous=None, force_full=False):
    """Search colour components first; periodically retry the original full view.

    ``detector`` still checks colour dominance, perimeter support and top-face
    geometry. A crop result is translated back before any confirmation/map.
    """
    height, width = frame.shape[:2]
    boxes = []
    if force_full:
        boxes = [(0, 0, width, height)]
    elif previous is not None:
        u, v = previous
        boxes = [(max(0, int(u)-100), max(0, int(v)-100),
                  min(width, int(u)+101), min(height, int(v)+101))]
    else:
        mask = mask_fn(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), color, 'material')
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:8]:
            if cv2.contourArea(contour) < 80:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            box = (max(0, x-70), max(0, y-70), min(width, x+w+70), min(height, y+h+70))
            # Merge overlapping padded regions to avoid duplicate Hough work.
            index = 0
            while index < len(boxes):
                other = boxes[index]
                if box[0] < other[2] and other[0] < box[2] and box[1] < other[3] and other[1] < box[3]:
                    box = (min(box[0], other[0]), min(box[1], other[1]),
                           max(box[2], other[2]), max(box[3], other[3]))
                    boxes.pop(index)
                    index = 0
                else:
                    index += 1
            boxes.append(box)
    rows = []
    for left, top, right, bottom in boxes:
        for result in detector(frame[top:bottom, left:right], expected_radius,
                               allow_black=str(color)=='5', hough_param2=15):
            if str(result['color']) == str(color):
                row = dict(result)
                row['u'], row['v'] = row['u']+left, row['v']+top
                rows.append(row)
    return rows
