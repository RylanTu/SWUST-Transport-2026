"""Find the middle printed ring used for station chassis alignment.

Candidates are located in a 640-pixel view, while concentric edge fits use
native capture pixels. The 640x480 coarse packet and 1920x1080 fine packet
retain the MCU's existing origins after lens correction.
"""

import json
import math
import uuid
from itertools import combinations
from pathlib import Path

import cv2
import numpy as np


DEFAULT_TARGET = (340.0, 140.0)
LEGACY_COARSE_TARGET = (316.0, 238.0)
LEGACY_FINE_TARGET = (955.0, 519.0)
_undistort_key = None
_undistort_maps = None


def save_station_failure(frame, details, folder):
    """Keep at most twelve failed station views, in their detection coordinates."""
    if frame is None:
        return None
    directory = Path(folder)
    directory.mkdir(parents=True, exist_ok=True)
    stem = 'station-' + uuid.uuid4().hex
    image_path = directory / (stem + '.jpg')
    if not cv2.imwrite(str(image_path), frame, [cv2.IMWRITE_JPEG_QUALITY, 92]):
        raise OSError('station failure image write failed')
    (directory / (stem + '.json')).write_text(
        json.dumps(dict(details, image=image_path.name), ensure_ascii=False, indent=2),
        encoding='utf-8')
    records = sorted(directory.glob('station-*.json'), key=lambda path: path.stat().st_mtime_ns,
                     reverse=True)
    for record in records[12:]:
        stale_image = record.with_suffix('.jpg')
        if stale_image.exists():
            stale_image.unlink()
        record.unlink()
    return str(image_path)


def station_undistort(frame, matrix, distortion, roi=None):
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
    maps = _undistort_maps
    if roi is not None:
        left, top, output_width, output_height = roi
        if not (0 <= left <= width-output_width and 0 <= top <= height-output_height
                and output_width > 0 and output_height > 0):
            raise ValueError('station correction ROI')
        # Slice the output maps, not the source image: interpolation still
        # reads native source pixels across the crop boundary.
        maps = tuple(mapping[top:top+output_height, left:left+output_width] for mapping in maps)
    return cv2.remap(frame, *maps, cv2.INTER_LINEAR)


def _normalize_ring_lighting(gray, radius):
    """Estimate slow lighting variation cheaply; retain native edge pixels."""
    scale=min(1.0,64.0/max(gray.shape))
    size=(max(1,round(gray.shape[1]*scale)),max(1,round(gray.shape[0]*scale)))
    background=cv2.resize(gray,size,interpolation=cv2.INTER_AREA)
    background=cv2.GaussianBlur(background,(0,0),max(1.0,radius*.35*scale))
    background=cv2.resize(background,(gray.shape[1],gray.shape[0]),interpolation=cv2.INTER_LINEAR)
    return cv2.divide(gray,np.maximum(background,1),scale=128)


def refine_ring_center(frame, circle):
    """Keep clean native edges; retry laminate and uneven light only on failure."""
    fitted,accepted=_refine_ring_center(frame,circle)
    if accepted or circle[2]<=90:
        return fitted,accepted
    inner=(circle[0],circle[1],circle[2]*.8)
    # Preserve the clean-frame fast path. Every retry must pass the same
    # concentric edge, coverage, residual and shared-centre validation.
    retries=((circle,True,False),(circle,False,True),(circle,True,True),
             (inner,False,False),(inner,True,False),
             (inner,False,True),(inner,True,True))
    for seed,smooth,normalize in retries:
        fitted,accepted=_refine_ring_center(frame,seed,smooth_texture=smooth,
                                           normalize_lighting=normalize)
        if accepted:
            break
    return (fitted[0],fitted[1],circle[2]),accepted


def _printed_edge_support(gray, center, axes, angle, clipped):
    """Printed dark lines have bright pixels on BOTH sides of their edge.

    A shadow boundary has only one bright side. Test angular coverage rather
    than global brightness, so local shading and partial occlusion are allowed.
    """
    theta=np.arange(64,dtype=np.float32)*(2*np.pi/64)
    rotation=math.radians(angle)
    a,b=axes[0]/2,axes[1]/2
    offset=max(3.0,math.sqrt(a*b)*.035)
    # Sample all five concentric traces in one remap. This keeps the same
    # two-sided dark-line test while avoiding five native calls per ellipse.
    delta = np.array((-2*offset, -offset, 0, offset, 2*offset))[:, None]
    x = (a+delta)*np.cos(theta)
    y = (b+delta)*np.sin(theta)
    map_x = center[0]+x*math.cos(rotation)-y*math.sin(rotation)
    map_y = center[1]+x*math.sin(rotation)+y*math.cos(rotation)
    valid = np.all((map_x>=0)&(map_x<gray.shape[1]-1)
                   &(map_y>=0)&(map_y<gray.shape[0]-1), axis=0)
    samples = cv2.remap(gray, map_x.astype(np.float32), map_y.astype(np.float32),
                        cv2.INTER_LINEAR).astype(float)
    dark = valid & (samples[1:4].min(axis=0)+4 < np.minimum(samples[0],samples[4]))
    sectors=np.unique(np.flatnonzero(dark)//4)
    return len(sectors)>=(6 if clipped else 8)


def _occluded_ring_contours(edges, center, radius):
    """Split broken arcs by radius only after intact printed edges fail."""
    ey, ex = np.nonzero(edges)
    distances = np.hypot(ex-center[0], ey-center[1])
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
            yield np.column_stack((ex[band], ey[band])).astype(np.float32)[:, None, :]
        if len(selected_peaks) == 8:
            break


def _refine_ring_center(frame, circle, smooth_texture=False, normalize_lighting=False):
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
    if normalize_lighting:
        gray=_normalize_ring_lighting(gray,radius)
    # Native captures show the laminate's fine weave, which splits printed
    # rings into many short contours. A fixed three-pixel blur suppressed it
    # only in the 640 view. Scale smoothing with ring size without resizing
    # the pixels used for the ellipse fit; retain the low-resolution path.
    sigma=max(.7,radius/60*.5) if smooth_texture else .7
    kernel=max(3,int(math.ceil(6*sigma))|1) if smooth_texture else 3
    low,high=(10,35) if normalize_lighting else (20,70)
    edges = cv2.Canny(cv2.GaussianBlur(gray, (kernel, kernel), sigma), low, high)
    if not smooth_texture and radius>90 and np.count_nonzero(edges)>edges.size*.04:
        # Dense laminate texture is identifiable before constructing thousands
        # of short contours. Suppress it early to keep serial replies timely.
        sigma=max(.7,radius/60)
        kernel=max(3,int(math.ceil(6*sigma))|1)
        edges=cv2.Canny(cv2.GaussianBlur(gray,(kernel,kernel),sigma),10,35)
    contours = list(cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2])
    fits = []

    def observed_contours():
        yield from contours
        # Digits and raised block tops are filtered below. When two intact,
        # separated concentric edges survive, keep the existing ellipse result
        # and avoid scanning every native edge pixel for an occlusion fallback.
        if any(math.hypot(a[0]-b[0], a[1]-b[1]) <= max(2, radius*0.025)
               and abs(a[3]-b[3]) >= max(4, radius*0.12)
               for a, b in combinations(fits, 2)):
            return
        yield from _occluded_ring_contours(edges, (u-left, v-top), radius)

    for contour in observed_contours():
        if len(contour) < 40:
            continue
        clipped = u-radius < 0 or u+radius >= width or v-radius < 0 or v+radius >= height
        if clipped:
            # A short edge arc makes an unconstrained ellipse unstable.
            # Fit the observed pixels to a circle, still validating multiple
            # separated concentric edges below. Never accept the seed itself.
            points = contour[:,0,:].astype(float)
            design = np.column_stack((2*points, np.ones(len(points))))
            fit = np.linalg.lstsq(design, np.sum(points*points,axis=1),rcond=-1.0)[0]
            cx,cy=float(fit[0]),float(fit[1])
            square=fit[2]+cx*cx+cy*cy
            if square<=0:
                continue
            ew=eh=2*math.sqrt(square)
            angle=0
        else:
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
        # Frame-edge clipping is distinct from occlusion inside the image.
        # Accept a shorter observed arc only there; concentric radii, shared
        # centre, seed proximity and fit residual remain mandatory.
        clipped = u-radius < 0 or u+radius >= width or v-radius < 0 or v+radius >= height
        required_sectors = 6 if clipped else 10
        if len(np.unique(sectors)) < required_sectors or residual > max(1.5, radius * 0.012):
            continue
        if not _printed_edge_support(gray,(cx,cy),(ew,eh),angle,clipped):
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


def fine_station_roi(shape, target=DEFAULT_TARGET):
    """Native output rectangle with the shared target at the fine packet origin."""
    if shape[:2] != (2464, 3264):
        raise ValueError('station sensor size')
    resized_width = round(3264 * 480 / 2464)
    left_pad = (640 - resized_width) // 2
    sensor_x = (target[0] - left_pad + 0.5) * 3264 / resized_width - 0.5
    sensor_y = (target[1] + 0.5) * 2464 / 480 - 0.5
    left = round(sensor_x - LEGACY_FINE_TARGET[0])
    top = round(sensor_y - LEGACY_FINE_TARGET[1])
    if not (0 <= left <= 3264 - 1920 and 0 <= top <= 2464 - 1080):
        raise ValueError('station target outside fine view')
    return left, top, 1920, 1080


def fine_station_crop(frame, target=DEFAULT_TARGET):
    """Place the shared working-view target at the MCU's fine packet origin."""
    left, top, width, height = fine_station_roi(frame.shape, target)
    return frame[top:top+height, left:left+width]


def coarse_packet_center(center, target=DEFAULT_TARGET):
    """Encode an actual circle centre for the unchanged STM32 coarse origin."""
    # Older Jetson NumPy returns numpy.float64 from round(np.float64).
    # Explicit integer conversion keeps each protocol field exactly 4 digits.
    u = int(round(float(center[0]) + LEGACY_COARSE_TARGET[0] - target[0]))
    v = int(round(float(center[1]) + LEGACY_COARSE_TARGET[1] - target[1]))
    if not (0 <= u <= 9999 and 0 <= v <= 9999):
        raise ValueError('station packet coordinate')
    return u, v


def clipped_ring_search(circles):
    """Bring an out-of-frame third centre into view; never declare alignment.
    No test that the visible pair lies to one side of the image midline.
    """
    if len(circles)!=2:
        return None
    left,right=sorted(circles,key=lambda row:row[0])
    spacing=math.hypot(right[0]-left[0],right[1]-left[1])
    radius=max(left[2],right[2])
    if not 120<=spacing<=280 or min(left[2],right[2])<=0:
        return None
    if radius/min(left[2],right[2])>1.9 or abs(right[1]-left[1])>spacing*.35:
        return None
    missing_left,missing_right=2*left[0]-right[0],2*right[0]-left[0]
    outside_left,outside_right=missing_left<0,missing_right>639
    if outside_left==outside_right:
        return None
    overhang=-missing_left if outside_left else missing_right-639
    if overhang>radius*1.5:
        return None
    distance=(overhang+radius+8)*1.1805555
    return dict(kind='search',search_axis='x',search_mm=-distance if outside_left else distance,
                u=left[0] if outside_left else right[0],v=(left[1]+right[1])/2,
                r=radius,line_angle_deg=math.degrees(math.atan2(right[1]-left[1],right[0]-left[0])),
                circles=circles)


def _station_triples(circles, target):
    """Rank measured triples using the existing spacing and parallel checks."""
    triples=[]
    for left,middle,right in combinations(sorted(circles,key=lambda row:row[0]),3):
        first=math.hypot(middle[0]-left[0],middle[1]-left[1])
        second=math.hypot(right[0]-middle[0],right[1]-middle[1])
        if not (120<=first<=280 and 120<=second<=280):
            continue
        if abs(first-second)>45 or max(left[2],middle[2],right[2])/min(left[2],middle[2],right[2])>1.9:
            continue
        points=np.array([left[:2],middle[:2],right[:2]],dtype=np.float32)
        vx,vy,cx,cy=cv2.fitLine(points,cv2.DIST_L2,0,0.01,0.01).ravel()
        if vx<0:vx,vy=-vx,-vy
        residual=np.abs((points[:,0]-cx)*vy-(points[:,1]-cy)*vx)
        if float(residual.max())>max(6,.04*(first+second)/2):
            continue
        angle=math.degrees(math.atan2(float(vy),float(vx)))
        if abs(angle)>20:
            continue
        score=abs(first-second)+4*float(residual.sum())+.25*math.hypot(
            middle[0]-target[0],middle[1]-target[1])
        triples.append((score,(left,middle,right),angle))
    return triples


def _station_seed_order(circles, target):
    """Search the likely ring row first; every seed still needs real edge fits.

    Digits and text can produce many Hough seeds. Group nearby outlines,
    propose a three-ring row, then retain original outline order within each
    group. If that proposal fails verification, the remaining search stays.
    """
    groups=[]
    for index,circle in enumerate(circles):
        group=next((g for g in groups if math.hypot(circle[0]-g[0][0],circle[1]-g[0][1])<20),None)
        if group is None:groups.append((circle,[index]))
        else:group[1].append(index)
    proposals=_station_triples([group[0] for group in groups],target)
    if not proposals:return circles,None
    guide=min(proposals,key=lambda row:row[0])[1]
    first=[index for group in groups if group[0] in guide for index in group[1]]
    indices=set(first)
    return [circles[index] for index in first]+[row for index,row in enumerate(circles) if index not in indices],guide


def find_station_center(frame, fine=False, target=DEFAULT_TARGET, previous=None, diagnostics=None, native_refine=True, local_only=False, prefilter=True, seed_rows=None, retry_lighting=True):
    """Locate in a small view, then fit edges at the capture's native resolution.

    Fine packets remain in the 1920x1080 crop coordinates. Coarse packets
    remain in the shared 640x480 view, even when refined on 3264x2464 pixels.
    """
    shape = frame.shape[:2]
    if diagnostics is not None:
        diagnostics['ground_rings']=0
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
    if not retry_lighting:
        # Retry only after missing actual ground-ring evidence. Normalize slow
        # glare/shading, then retain all concentric-edge and triple checks.
        gray=_normalize_ring_lighting(gray,60)
    def lighting_fallback():
        if not retry_lighting or fine:
            return None
        return find_station_center(frame,target=target,diagnostics=diagnostics,
                                   native_refine=native_refine,prefilter=False,
                                   retry_lighting=False)
    def detect(image, offset=(0, 0)):
        candidates = []
        # Search large outer rings separately: a strong material top must not
        # suppress the ground ring through Hough's minimum-centre distance.
        for minimum, maximum in ((45, 80), (28, 68)):
            found = cv2.HoughCircles(image, cv2.HOUGH_GRADIENT, dp=1.4,
                                     minDist=100, param1=90, param2=34 if retry_lighting else 28,
                                     minRadius=minimum, maxRadius=maximum)
            if found is not None:
                candidates.extend((float(x)+offset[0], float(y)+offset[1], float(r))
                                  for x, y, r in found[0][:16])
        return candidates
    circles = list(seed_rows) if seed_rows is not None else []
    # Short clipped arcs are sensitive to seed changes. Re-search those frames;
    # track only a fully in-frame, already validated triple.
    coarse_tracking = (not fine and previous is not None and len(previous)==3 and
                       all(r<x<640-r and r<y<480-r for x,y,r in previous))
    if fine and previous is not None:
        x, y = (previous[0]+0.5)/sx-0.5, (previous[1]+0.5)/sy-0.5
        # dp=1.4: align ROI origins to its seven-pixel lattice. This keeps
        # the Hough grid consistent with a full-frame search.
        left, top = max(0, (int(x)-110)//7*7), max(0, (int(y)-110)//7*7)
        right, bottom = min(gray.shape[1], int(x)+111), min(gray.shape[0], int(y)+111)
        if right > left and bottom > top:
            circles = detect(gray[top:bottom, left:right], (left, top))
    if coarse_tracking:
        circles = [tuple(row) for row in previous]
    if not circles and not (fine and previous is not None and local_only):
        circles = detect(gray)
    if (prefilter and native_refine and not fine and shape==(2464,3264)
            and len(circles)>6 and not coarse_tracking):
        # Only noisy searches need this screening pass. Reuse the Hough seeds
        # instead of searching twice; clean triples retain their fast path.
        guide=find_station_center(frame,target=target,native_refine=False,seed_rows=circles)
        if (guide is not None and guide.get('kind','center')=='center' and
                all(r<x<640-r and r<y<480-r for x,y,r in guide['circles'])):
            return find_station_center(frame,target=target,previous=guide['circles'],
                diagnostics=diagnostics,native_refine=True,prefilter=False)
    if fine:
        anchor = ((previous[0]+.5)/sx-.5,(previous[1]+.5)/sy-.5) if previous is not None else target
        # Reject distant candidates before any native edge fitting.
        circles=[row for row in circles if abs(row[0]-target[0])<=104 and abs(row[1]-target[1])<=104]
        circles.sort(key=lambda row:(row[0]-anchor[0])**2+(row[1]-anchor[1])**2)
    if not circles:
        return lighting_fallback()
    guide=None
    if not fine and not coarse_tracking:
        circles,guide=_station_seed_order(circles,target)
    refined_count = 0
    refined = []
    for x, y, r in circles:
        # Do not fit the same accepted concentric family twice after the two
        # Hough radius passes. Rejected seeds still allow another outline.
        if any(math.hypot(x-row[0],y-row[1])<20 for row in refined):
            continue
        if (not fine and len(refined)==2 and
                clipped_ring_search(refined) is not None):
            # Two verified ground rings already define the row. Only when
            # their neighbour is outside the frame, skip distant text/claw
            # seeds. Keep a generous band for seed error and clipped arcs;
            # an along-row seed still needs the full physical edge checks.
            a,b=refined
            dx,dy=b[0]-a[0],b[1]-a[1]
            spacing=math.hypot(dx,dy)
            distance=abs((x-a[0])*dy-(y-a[1])*dx)/spacing
            if distance>max(24,spacing*.15):
                if diagnostics is not None:
                    diagnostics['two_ring_skipped']=diagnostics.get('two_ring_skipped',0)+1
                continue
        native = ((x-pad+0.5)*sx-0.5, (y+0.5)*sy-0.5, r*(sx+sy)/2)
        # Direction can be validated on the corrected small view. Fine
        # positioning refines only the selected middle on native pixels below.
        fitted, accepted = refine_ring_center(frame if native_refine else view,
                                              native if native_refine else (x,y,r))
        if not accepted:
            continue
        # The two searches can find the same concentric family. Keep its
        # outer-radius candidate without manufacturing a three-ring line.
        point = (((fitted[0]+0.5)/sx-0.5+pad, (fitted[1]+0.5)/sy-0.5, r)
                 if native_refine else (fitted[0],fitted[1],r))
        duplicate = next((i for i, row in enumerate(refined)
                          if math.hypot(point[0]-row[0], point[1]-row[1]) < 20), None)
        if duplicate is not None:
            if r > refined[duplicate][2]:
                refined[duplicate] = point
            continue
        refined_count += 1
        refined.append(point)
        if (guide is not None and len(refined)==3 and
                all(any(math.hypot(row[0]-seed[0],row[1]-seed[1])<20 for row in refined)
                    for seed in guide) and _station_triples(refined,target)):
            # All three proposed ground rings were measured in this frame.
            # No need to fit digits, text or another outline of the same ring.
            break
        if fine and abs(point[0]-target[0])<=100 and abs(point[1]-target[1])<=100:
            break  # Nearest validated native ring; no unrelated ROI fits.
    if coarse_tracking and len(refined)!=3:
        # Tracking is confined to this request and verified on current pixels.
        # A moved/missing circle falls back to a full search immediately.
        return find_station_center(frame,fine=False,target=target,diagnostics=diagnostics,
                                   native_refine=native_refine,prefilter=False)
    # Two measured rings may provide a seed for the clipped third ring.
    # The seed is only a search location: actual concentric arc pixels must
    # pass the native fit before a third centre enters the line calculation.
    if not fine and len(refined)==2:
        first,second=sorted(refined,key=lambda row:row[0])
        spacing=math.hypot(second[0]-first[0],second[1]-first[1])
        if 120<=spacing<=280 and abs(second[1]-first[1])<=60:
            for anchor,other in ((first,second),(second,first)):
                x,y=2*anchor[0]-other[0],2*anchor[1]-other[1]
                r=anchor[2]
                if not (-r*.8<x<r or 640-r<x<640+r*.8):
                    continue
                for offset in (0,-r*.12,r*.12):
                    native=((x+offset-pad+.5)*sx-.5,(y+.5)*sy-.5,r*(sx+sy)/2)
                    fitted,accepted=refine_ring_center(frame if native_refine else view,
                        native if native_refine else (x+offset,y,r))
                    if not accepted:
                        continue
                    point=(((fitted[0]+.5)/sx-.5+pad,(fitted[1]+.5)/sy-.5,r)
                           if native_refine else (fitted[0],fitted[1],r))
                    if any(math.hypot(point[0]-row[0],point[1]-row[1])<20 for row in refined):
                        continue
                    refined.append(point)
                    refined_count+=1
                    break
    circles = sorted(refined, key=lambda row: row[0])
    if diagnostics is not None:
        diagnostics['ground_rings']=len(circles)
    if not circles:
        return lighting_fallback()
    if fine:
        near = [circle for circle in circles
                if abs(circle[0]-target[0]) <= 100 and abs(circle[1]-target[1]) <= 100]
        if not near:
            return None
        anchor = ((previous[0]+0.5)/sx-0.5, (previous[1]+0.5)/sy-0.5) if previous is not None else target
        center = min(near, key=lambda row: (row[0]-anchor[0])**2+(row[1]-anchor[1])**2)
    else:
        triples = _station_triples(circles,target)
        if not triples:
            return clipped_ring_search(circles)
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
    if center.get('kind') == 'search':
        distance = float(center['search_mm'])
        if not math.isfinite(distance) or abs(distance) > 999.9:
            raise ValueError('station search distance')
        axis = center.get('search_axis','x')
        if axis not in ('x','y'):
            raise ValueError('station search axis')
        code = 'V' if axis=='y' else 'S'
        # Type 3 is seeking, never an aligned middle-ring position.
        return f"000000003{code}{'+' if distance >= 0 else '-'}{int(round(abs(distance)*10)):04d}"
    u, v = coarse_packet_center((center['u'], center['v']), target)
    angle = float(center['line_angle_deg'])
    if not math.isfinite(angle):
        raise ValueError('station line angle')
    tenths = round(abs(angle) * 10)
    if tenths > 9999:
        raise ValueError('station line angle')
    return f'{u:04d}{v:04d}2A{"-" if angle < 0 else "+"}{tenths:04d}'


def station_fine_packet(center):
    """Native fine centre and its same-frame three-ring angle in 15 bytes."""
    u,v=int(round(float(center['u']))),int(round(float(center['v'])))
    angle=float(center['line_angle_deg'])
    if not (0<=u<=9999 and 0<=v<=9999 and math.isfinite(angle)):
        raise ValueError('station fine observation')
    tenths=int(round(abs(angle)*10))
    if tenths>9999:raise ValueError('station fine angle')
    return '%04d%04d2A%s%04d' % (u,v,'-' if angle<0 else '+',tenths)


def station_joint_center(full_frame,fine_frame,target=DEFAULT_TARGET,
                         previous=None,line_previous=None,diagnostics=None):
    """Same-capture direction on a small view, native fit of its middle only.

    Every outside ring still passes concentric-edge and shadow validation on
    current pixels. History is only a search seed, never a cached observation.
    """
    line_diagnostics={}
    line=find_station_center(full_frame,fine=False,target=target,
                             previous=line_previous,diagnostics=line_diagnostics,
                             native_refine=False)
    if diagnostics is not None:diagnostics.update(line_diagnostics)
    if line is None or line.get('kind','center')!='center':
        if diagnostics is not None: diagnostics['rejected_at']='three_ring_confirmation'
        return None
    if diagnostics is not None:
        diagnostics['line_center']=[float(line['u']),float(line['v'])]
        diagnostics['line_circles']=line.get('circles')
        diagnostics['line_angle_deg']=float(line['line_angle_deg'])
    if full_frame.shape[:2]==(2464,3264):
        sx,sy=3264/636,2464/480
        u=LEGACY_FINE_TARGET[0]+(line['u']-target[0])*sx
        v=LEGACY_FINE_TARGET[1]+(line['v']-target[1])*sy
    else:
        # Retain the legacy non-CSI crop mapping.
        sx,sy=fine_frame.shape[1]/640,fine_frame.shape[0]/480
        u,v=line['u']*sx,line['v']*sy
    if diagnostics is not None: diagnostics['native_seed']=[float(u),float(v)]
    if not (0<=u<fine_frame.shape[1] and 0<=v<fine_frame.shape[0]):
        if diagnostics is not None: diagnostics['rejected_at']='outside_crop'
        return None
    # Retain the existing fine-stage acquisition window (100 small-view
    # pixels = 300 native crop pixels). Never act on a distant corner ring.
    if abs(u-LEGACY_FINE_TARGET[0])>300 or abs(v-LEGACY_FINE_TARGET[1])>300:
        if diagnostics is not None: diagnostics['rejected_at']='outside_fine_window'
        return None
    # Resolve the circle locally rather than treating a reduced-image centre
    # as a native fitting seed. Laminate/glare can bias that centre by pixels.
    center=find_station_center(fine_frame,fine=True,previous=(u,v),local_only=True)
    if center is None:
        if diagnostics is not None: diagnostics['rejected_at']='native_middle_fit'
        return None
    if diagnostics is not None: diagnostics['native_center']=[float(center['u']),float(center['v'])]
    if math.hypot((center['u']-u)/sx,(center['v']-v)/sy)>12:
        if diagnostics is not None: diagnostics['rejected_at']='middle_identity_mismatch'
        return None
    return dict(center,line_angle_deg=float(line['line_angle_deg']),
                line_circles=line.get('circles'))
