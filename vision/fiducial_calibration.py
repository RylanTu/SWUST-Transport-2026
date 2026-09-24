"""Self-contained square fiducials for camera, ground and gripper calibration."""
import math
import cv2
import numpy as np

GRID_COLS = 4
GRID_ROWS = 3
TAG_MM = 30.0
GAP_MM = 10.0
PITCH_MM = TAG_MM + GAP_MM
BOARD_WIDTH_MM = GRID_COLS * TAG_MM + (GRID_COLS - 1) * GAP_MM
BOARD_HEIGHT_MM = GRID_ROWS * TAG_MM + (GRID_ROWS - 1) * GAP_MM
DATA_POSITIONS = [(r, c) for r in range(4) for c in range(4)
                  if (r, c) not in ((0, 0), (0, 3), (3, 3), (3, 0))]


def marker_matrix(tag_id):
    """Return a 6x6 marker; 1 is black. IDs 0..63 include complement checks."""
    if isinstance(tag_id, bool) or not isinstance(tag_id, int) or not 0 <= tag_id < 64:
        raise ValueError('标签ID必须为0至63')
    cells = np.ones((6, 6), np.uint8)
    inner = np.zeros((4, 4), np.uint8)
    inner[0, 0] = 1  # unique orientation; the other three inner corners stay white
    bits = [(tag_id >> shift) & 1 for shift in range(5, -1, -1)]
    payload = bits + [1 - bit for bit in bits]
    for (row, col), bit in zip(DATA_POSITIONS, payload):
        inner[row, col] = bit
    cells[1:5, 1:5] = inner
    return cells


def decode_matrix(cells):
    cells = np.asarray(cells, np.uint8)
    if cells.shape != (6, 6):
        return None
    if not (np.all(cells[0]) and np.all(cells[5]) and np.all(cells[:, 0]) and np.all(cells[:, 5])):
        return None
    for rotation in range(4):
        candidate = np.rot90(cells, rotation)
        inner = candidate[1:5, 1:5]
        if tuple(inner[r, c] for r, c in ((0, 0), (0, 3), (3, 3), (3, 0))) != (1, 0, 0, 0):
            continue
        payload = [int(inner[r, c]) for r, c in DATA_POSITIONS]
        if payload[6:] != [1 - bit for bit in payload[:6]]:
            continue
        tag_id = sum(bit << (5-index) for index, bit in enumerate(payload[:6]))
        # np.rot90 rotates image content CCW; rotate detected image corners in
        # the same direction so they remain TL,TR,BR,BL in marker coordinates.
        return tag_id, rotation
    return None


def _order_quad(points):
    points = np.asarray(points, np.float32).reshape(4, 2)
    total = points.sum(axis=1)
    difference = np.diff(points, axis=1).reshape(-1)
    return np.array([points[np.argmin(total)], points[np.argmin(difference)],
                     points[np.argmax(total)], points[np.argmax(difference)]], np.float32)


def detect(frame, min_area=300):
    """Return decoded tags with canonical TL,TR,BR,BL subpixel corners."""
    if frame is None or frame.size == 0:
        raise ValueError('画面为空')
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame.copy()
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    binary = cv2.adaptiveThreshold(blur, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                   cv2.THRESH_BINARY_INV, 31, 7)
    contours, _ = cv2.findContours(binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    destination = np.array([[0, 0], [119, 0], [119, 119], [0, 119]], np.float32)
    found = {}
    for contour in contours:
        area = abs(cv2.contourArea(contour))
        if area < min_area:
            continue
        perimeter = cv2.arcLength(contour, True)
        polygon = cv2.approxPolyDP(contour, .035 * perimeter, True)
        if len(polygon) != 4 or not cv2.isContourConvex(polygon):
            continue
        corners = _order_quad(polygon[:, 0, :])
        sides = [np.linalg.norm(corners[(i+1) % 4]-corners[i]) for i in range(4)]
        if min(sides) < 15 or max(sides) / min(sides) > 1.8:
            continue
        warp = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(corners, destination), (120, 120))
        # Exposure compensation and board shadows can put both printed white
        # cells and black ink below the old absolute threshold of 128.  Choose
        # a threshold independently for each marker so local illumination does
        # not turn all 36 cells black.
        cell_threshold, _ = cv2.threshold(warp, 0, 255,
                                          cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        cells = np.zeros((6, 6), np.uint8)
        for row in range(6):
            for col in range(6):
                patch = warp[row*20+5:(row+1)*20-5, col*20+5:(col+1)*20-5]
                cells[row, col] = 1 if float(np.mean(patch)) <= cell_threshold else 0
        decoded = decode_matrix(cells)
        if decoded is None:
            continue
        tag_id, rotation = decoded
        canonical = np.roll(corners, -rotation, axis=0)
        cv2.cornerSubPix(gray, canonical, (4, 4), (-1, -1),
                         (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 20, .01))
        if tag_id not in found or area > found[tag_id]['area']:
            found[tag_id] = dict(id=tag_id, corners=canonical, area=float(area))
    return [found[key] for key in sorted(found)]


def board_tag_corners(tag_id, tag_mm=TAG_MM, gap_mm=GAP_MM):
    if not 0 <= tag_id < GRID_COLS * GRID_ROWS:
        raise ValueError('标签不属于标定板')
    col, row = tag_id % GRID_COLS, tag_id // GRID_COLS
    pitch = float(tag_mm) + float(gap_mm)
    left, bottom = col * pitch, row * pitch
    return np.array([[left, bottom + tag_mm, 0], [left + tag_mm, bottom + tag_mm, 0],
                     [left + tag_mm, bottom, 0], [left, bottom, 0]], np.float32)


def board_correspondences(frame, minimum=4, tag_mm=TAG_MM, gap_mm=GAP_MM):
    tags = [tag for tag in detect(frame) if tag['id'] < GRID_COLS * GRID_ROWS]
    if len(tags) < minimum:
        raise ValueError('只识别到%d个标定标签，至少需要%d个；请保持纸张平整、清晰并靠近相机' % (len(tags), minimum))
    object_points = np.concatenate([board_tag_corners(tag['id'], tag_mm, gap_mm) for tag in tags])
    image_points = np.concatenate([tag['corners'] for tag in tags]).astype(np.float32)
    return object_points, image_points, tags


def calibrate_camera(samples, image_size=(640, 480)):
    if len(samples) < 12:
        raise ValueError('至少采集12个不同位置和倾角的标签板画面')
    objects, images = [], []
    for obj, img in samples:
        objects.append(np.asarray(obj, np.float32))
        images.append(np.asarray(img, np.float32).reshape(-1, 1, 2))
    rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(objects, images, image_size, None, None)
    if not math.isfinite(rms) or rms > 1.2 or not np.isfinite(matrix).all() or not np.isfinite(distortion).all():
        raise ValueError('标签重投影RMS %.2fpx，要求不超过1.2px；请重新采样' % rms)
    return dict(rms_px=float(rms), matrix=matrix.tolist(), distortion=distortion.tolist(),
                image_size=list(image_size), pattern='swust-fiducial-v1', sample_count=len(samples))


def estimate_ground(frame, lens, origin_x_mm, origin_y_mm, tag_mm=TAG_MM):
    if not math.isfinite(float(tag_mm)) or float(tag_mm)<=0:
        raise ValueError('标签实测边长必须为正数')
    gap_mm = GAP_MM * float(tag_mm) / TAG_MM
    obj, raw_uv, tags = board_correspondences(frame, minimum=6, tag_mm=tag_mm, gap_mm=gap_mm)
    matrix = np.asarray(lens['matrix'], np.float64)
    distortion = np.asarray(lens['distortion'], np.float64)
    # IPPE is numerically better conditioned for this planar board than the
    # generic iterative initializer, especially when the board is viewed at a
    # shallow angle.  This prevents an exaggerated camera-height solution.
    ok, rvec, tvec = cv2.solvePnP(obj, raw_uv, matrix, distortion, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise ValueError('无法计算摄像头相对地面的位姿')
    projected, _ = cv2.projectPoints(obj, rvec, tvec, matrix, distortion)
    reprojection = np.linalg.norm(projected.reshape(-1, 2)-raw_uv, axis=1)
    if float(np.max(reprojection)) > 2.5:
        raise ValueError('标签最大重投影误差%.2fpx超过2.5px；检查纸张平整度和清晰度' % float(np.max(reprojection)))
    rotation, _ = cv2.Rodrigues(rvec)
    camera_board = (-rotation.T @ tvec).reshape(3)
    if camera_board[2] <= 0:
        raise ValueError('解算的摄像头高度必须为正；检查标定板方向和打印尺寸')
    corrected = cv2.undistortPoints(raw_uv.reshape(-1, 1, 2), matrix, distortion, P=matrix).reshape(-1, 2)
    body_xy = obj[:, :2] + np.array([origin_x_mm, origin_y_mm])
    homography, _ = cv2.findHomography(corrected, body_xy, 0)
    mapped = cv2.perspectiveTransform(corrected.reshape(-1, 1, 2), homography).reshape(-1, 2)
    metric_error = np.linalg.norm(mapped-body_xy, axis=1)
    effective = np.array([[2, 0], [637, 0], [637, 479], [2, 479]], np.float64)
    ground_corners = cv2.perspectiveTransform(effective.reshape(-1, 1, 2), homography).reshape(-1, 2)
    board_origin=np.array([[origin_x_mm],[origin_y_mm],[0.0]])
    body_tvec=tvec-rotation@board_origin
    return dict(
        corners_uv=effective.tolist(), corners_xy_mm=ground_corners.tolist(),
        camera_x_mm=float(camera_board[0]+origin_x_mm),
        camera_y_mm=float(camera_board[1]+origin_y_mm),
        camera_height_mm=float(camera_board[2]), pixel_input='undistorted',
        camera_matrix=matrix.tolist(), distortion=distortion.tolist(),
        body_to_camera_rotation=rotation.tolist(),body_to_camera_translation=body_tvec.reshape(3).tolist(),
        ground_h=homography.tolist(), detected_ids=[tag['id'] for tag in tags],
        metrics=dict(reprojection_rms_px=float(np.sqrt(np.mean(reprojection**2))),
                     reprojection_max_px=float(np.max(reprojection)),
                     ground_rms_mm=float(np.sqrt(np.mean(metric_error**2))),
                     ground_max_mm=float(np.max(metric_error))))


def ground_point_from_pixel(u, v, lens, ground):
    """Map a raw camera pixel on the ground plane into body X/Y millimetres."""
    if not all(math.isfinite(float(value)) for value in (u, v)) or not 0 <= u <= 639 or not 0 <= v <= 479:
        raise ValueError('靶点像素无效')
    matrix=np.asarray(lens['matrix'],np.float64)
    distortion=np.asarray(lens['distortion'],np.float64)
    raw=np.array([[[u,v]]],np.float64)
    corrected=cv2.undistortPoints(raw,matrix,distortion,P=matrix)
    homography=np.asarray(ground['ground_h'],np.float64)
    body=cv2.perspectiveTransform(corrected,homography)[0,0]
    if not np.isfinite(body).all(): raise ValueError('靶点地面坐标解算失败')
    return dict(x_mm=float(body[0]),y_mm=float(body[1]),u=float(u),v=float(v))


def fit_arm_xy(samples):
    if len(samples)<6: raise ValueError('至少需要6个夹爪对准靶点样本')
    push=np.array([row['push_mm'] for row in samples],float)
    yaw=np.array([row['yaw_deg'] for row in samples],float)
    xy=np.array([[row['x_mm'],row['y_mm']] for row in samples],float)
    if np.ptp(push)<5 or np.ptp(yaw)<10:
        raise ValueError('对准样本需覆盖至少5mm推出和10度旋转')
    best=None
    for sign in (-1,1):
        for center in np.linspace(-360,360,7201):
            angle=np.radians(sign*(yaw-center));s=np.sin(angle);co=np.cos(angle)
            design=np.zeros((2*len(samples),4));target=np.zeros(2*len(samples))
            design[0::2,0]=1;design[0::2,2]=s;design[0::2,3]=push*s;target[0::2]=xy[:,0]
            design[1::2,1]=1;design[1::2,2]=co;design[1::2,3]=push*co;target[1::2]=xy[:,1]
            params=np.linalg.lstsq(design,target,rcond=-1)[0]
            residual=target-design@params
            score=float(np.sqrt(np.mean(residual**2)))
            if params[3]>0 and (best is None or score<best[0]): best=(score,sign,center,params,residual)
    if best is None: raise ValueError('无法拟合正向推出关系')
    score,sign,center,params,residual=best
    max_xy=float(np.max(np.linalg.norm(residual.reshape(-1,2),axis=1)))
    if max_xy>8:
        raise ValueError('夹爪平面拟合最大误差 %.2fmm，要求不超过8mm'%max_xy)
    return dict(pivot_x_mm=float(params[0]),pivot_y_mm=float(params[1]),
                reach_offset_mm=float(params[2]),reach_per_push=float(params[3]),
        yaw_center_deg=float(center % 360.0),yaw_sign=int(sign),
                metrics=dict(rms_xy_mm=score,max_xy_mm=max_xy,
                             sample_count=len(samples)))


def fit_lift(samples):
    if len(samples)<2: raise ValueError('至少需要地面和一个已知高度垫块的两个升降接触样本')
    lift=np.array([row['lift_mm'] for row in samples],float)
    height=np.array([row['contact_height_mm'] for row in samples],float)
    if np.ptp(lift)<10 or np.ptp(height)<10:
        raise ValueError('升降样本需覆盖至少10mm软件量和10mm实际高度')
    design=np.column_stack((np.ones(len(lift)),lift))
    params=np.linalg.lstsq(design,height,rcond=-1)[0]
    error=height-design@params
    if params[1]>=-.01: raise ValueError('升降方向无效；升降软件量增大时接触高度应降低')
    maximum=float(np.max(np.abs(error)))
    if len(samples)>=3 and maximum>2:
        raise ValueError('升降拟合最大误差 %.2fmm，要求不超过2mm'%maximum)
    return dict(lift_zero_height_mm=float(params[0]),lift_per_mm=float(-1/params[1]),
                metrics=dict(rms_z_mm=float(np.sqrt(np.mean(error**2))),max_z_mm=maximum,
                             sample_count=len(samples)))


def correct_pixel(config, u, v):
    if config.get('pixel_input') != 'undistorted':
        return float(u), float(v)
    matrix = np.asarray(config['camera_matrix'], np.float64)
    distortion = np.asarray(config['distortion'], np.float64)
    point = cv2.undistortPoints(np.array([[[u, v]]], np.float64), matrix, distortion, P=matrix)[0, 0]
    return float(point[0]), float(point[1])
