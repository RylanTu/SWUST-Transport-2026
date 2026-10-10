"""Single-file Jetson production vision service; no preview or GUI dependency."""
import os
import sys
import subprocess
import serial
import cv2
import numpy as np
import time 
import threading
import re
from collections import defaultdict, deque
from station_failure_writer import StationFailureWriter
from station_trace import StationTrace, StationTraceWriter
from qr_capture import configure_qr_exposure
from qr_diagnostics import QRFrameRecorder
from material_circle_fast import target_circles, undistort_maps
try:
    from pyzbar.pyzbar import decode
except (ImportError, OSError):
    decode = None  # New QR recognizer can use OpenCV without ZBar.
from pathlib import Path
from height_grasp import (GraspDistanceError, solve as solve_height_grasp,
                          target_height_mm as resolve_height_grasp,
                          pixel_at_reference_height, compensated_pose,
                          pixel_for_body_xy_at_reference)
from station_ring import (find_station_center, load_station_target,
                          fine_station_crop, coarse_packet_center, station_joint_center, station_fine_packet,
                          station_coarse_packet, station_undistort, fine_station_roi, save_station_failure)
from material_center_calibration import (center_bias, select_top_candidate,
                                         candidate_region_is_full)

# Recognition implementation is embedded for single-file deployment.
import json

KINDS = {'K': 'qr', 'B': 'barcode', 'G': 'shape', 'D': 'digits',
         'T': 'text', 'C': 'color', 'O': 'object3d'}


COLORS = {
    '1': [((0, 80, 50), (10, 255, 255)), ((170, 80, 50), (180, 255, 255))],
    '2': [((15, 70, 70), (35, 255, 255))],
    '3': [((109, 80, 45), (135, 255, 255))],
    '4': [((36, 55, 40), (85, 255, 255))],
    '5': [((0, 0, 0), (180, 255, 65))],
    '6': [((86, 35, 105), (108, 255, 255))],
}


class RecognitionError(RuntimeError):
    pass


class ColorCalibration:
    """Parked, transactional HSV calibration shared by every color recognizer."""
    def __init__(self, path=None):
        self.path = Path(path or os.getenv('SWUST_COLOR_CONFIG',
                         str(Path(__file__).resolve().parent / 'color_calibration.json')))
        self.saved = self.defaults()
        self.load_error = None
        if self.path.exists():
            try:
                data = json.loads(self.path.read_text(encoding='utf-8'))
                self.validate(data)
                # Upgrade the previous unmodified material-red preset; keep custom bands.
                legacy_red=json.loads(json.dumps(COLORS['1']))
                if data['groups']['material']['ranges']['1']==legacy_red:
                    data['groups']['material']['ranges']['1']=self.defaults()['groups']['material']['ranges']['1']
                self.saved = data
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.load_error = str(exc)
                print('Color config error; using defaults:', exc)
        self.draft = None
        self.samples = {}
        self.verified = set()
        self.dirty = False
        self.margins = [3, 15, 20]

    @staticmethod
    def defaults():
        data=json.loads(json.dumps({'version': 1, 'groups': {
            group: {'ranges': COLORS, 'controls': {}} for group in ('material', 'ring')}}))
        # Actual reflective red face can be magenta under the installed camera/light.
        data['groups']['material']['ranges']['1'][1][0]=[140,25,25]
        return data

    @staticmethod
    def validate(data):
        if not isinstance(data, dict) or data.get('version') != 1 or not isinstance(data.get('groups'), dict) or set(data['groups']) != {'material', 'ring'}:
            raise ValueError('CONFIG VERSION')
        for group in data['groups'].values():
            if not isinstance(group, dict) or not isinstance(group.get('ranges'), dict) or set(group['ranges']) != set('123456'):
                raise ValueError('CONFIG COLORS')
            for bands in group['ranges'].values():
                if not isinstance(bands, list) or not 1 <= len(bands) <= 2:
                    raise ValueError('CONFIG BANDS')
                for low, high in bands:
                    if len(low) != 3 or len(high) != 3:
                        raise ValueError('CONFIG HSV')
                    for a, b, limit in zip(low, high, (180, 255, 255)):
                        if type(a) is not int or type(b) is not int or not 0 <= a <= b <= limit:
                            raise ValueError('CONFIG LIMIT')
            controls = group.get('controls', {})
            if not isinstance(controls, dict) or set(controls) - {'exposure', 'white_balance'}:
                raise ValueError('CONFIG CONTROLS')
            for value in controls.values():
                if not isinstance(value, (int, float)) or not np.isfinite(value):
                    raise ValueError('CONFIG CONTROLS')

    @property
    def active(self):
        return self.draft is not None

    def begin(self):
        if self.active:
            raise RecognitionError('CAL BUSY')
        self.draft = json.loads(json.dumps(self.saved))
        self.samples = {}
        self.verified = set()
        self.dirty = False
        self.margins = [3, 15, 20]

    def cancel(self):
        self.draft = None
        self.samples = {}
        self.verified = set()
        self.dirty = False

    def ranges(self, group='material', draft=False):
        config = self.draft if draft and self.active else self.saved
        return config['groups'][group]['ranges']

    def reset(self, group):
        self.require_active()
        self.draft['groups'][group] = self.defaults()['groups'][group]
        self.samples = {k: v for k, v in self.samples.items() if k[0] != group}
        self.verified = {k for k in self.verified if k[0] != group}
        self.dirty = True

    def require_active(self):
        if not self.active:
            raise RecognitionError('CAL NOT ACTIVE')

    def sample(self, group, code, hsv_points):
        self.require_active()
        points = np.asarray(hsv_points, dtype=np.float32).reshape(-1, 3)
        if len(points) < 100 or not np.isfinite(points).all():
            raise RecognitionError('CAL QUALITY')
        if code == '5':
            # Reflected black caps are neutral grey; reject coloured/bright floor.
            valid = (points[:, 2] <= 65) | ((points[:, 1] <= 80) & (points[:, 2] <= 110))
        else:
            valid = (points[:, 1] >= 35) & (points[:, 2] >= 35) & (points[:, 2] <= 250)
        coverage = float(np.mean(valid))
        if coverage < 0.65:
            raise RecognitionError('CAL QUALITY')
        colored = points[valid]
        lo = np.percentile(colored, 5, axis=0)
        hi = np.percentile(colored, 95, axis=0)
        if code == '5':
            if np.median(colored[:, 2]) > 100:
                raise RecognitionError('CAL QUALITY')
            ceiling = min(120, int(hi[2])+self.margins[2])
            bands = [[[0, 0, 0], [180, 255, min(65, ceiling)]]]
            if ceiling > 65:
                bands.append([[0, 0, 66], [180, 80, ceiling]])
            spread = hi[2]-lo[2]
        else:
            # Hue is circular (179 and 0 are adjacent), including red across zero.
            hist = np.bincount(colored[:, 0].astype(int), minlength=180)
            center = int(np.argmax(hist))
            hue = (colored[:, 0]-center+90) % 180-90
            hlow, hhigh = np.percentile(hue, (5, 95))
            if hhigh-hlow > 24 or hi[1]-lo[1] > 140 or hi[2]-lo[2] > 150:
                raise RecognitionError('CAL QUALITY')
            start, end = int(np.floor(center+hlow))-self.margins[0], int(np.ceil(center+hhigh))+self.margins[0]
            slow, vlow = max(35, int(lo[1])-self.margins[1]), max(25, int(lo[2])-self.margins[2])
            shigh, vhigh = min(255, int(hi[1])+self.margins[1]), min(255, int(hi[2])+self.margins[2])
            if start < 0:
                intervals = [(0, end), (start+180, 179)]
            elif end >= 180:
                intervals = [(start, 179), (0, end-180)]
            else:
                intervals = [(start, end)]
            bands = [[[a, slow, vlow], [b, shigh, vhigh]] for a, b in intervals]
            spread = (hhigh-hlow)*2
        quality = int(round(100*coverage*max(0.5, 1-float(spread)/150)))
        self.draft['groups'][group]['ranges'][code] = bands
        self.samples[(group, code)] = points.copy()
        self.verified.discard((group, code))
        self.dirty = True
        return quality, int(round(100*coverage))

    def tune(self, group, code, axis):
        self.require_active()
        if (group, code) not in self.samples:
            raise RecognitionError('CAL NO SAMPLE')
        choices = ((3, 6, 10), (15, 30, 45), (20, 40, 60))[axis]
        self.margins[axis] = choices[(choices.index(self.margins[axis])+1) % 3]
        return self.sample(group, code, self.samples[(group, code)])

    def preview(self, group, code, hsv_points):
        self.require_active()
        if (group, code) not in self.samples:
            raise RecognitionError('CAL NO SAMPLE')
        scores = color_point_scores(hsv_points, self.ranges(group, draft=True))
        ranked = sorted(scores, key=scores.get, reverse=True)
        best, second = ranked[:2]
        coverage = int(round(100*scores[best]))
        quality = int(round(100*max(0, scores[best]-scores[second])))
        if best != code or scores[best] < 0.65 or scores[best]-scores[second] < 0.15:
            self.verified.discard((group, code))
            raise RecognitionError('CAL CONFLICT')
        self.verified.add((group, code))
        return quality, coverage, best

    def save(self):
        self.require_active()
        if not self.dirty:
            raise RecognitionError('CAL NO SAMPLE')
        if set(self.samples) - self.verified:
            raise RecognitionError('CAL VERIFY')
        # Recheck earlier samples after later edits before committing all groups.
        for (group, code), points in self.samples.items():
            self.preview(group, code, points)
        self.validate(self.draft)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        import tempfile
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=str(self.path.parent),
                                             prefix=self.path.name+'.', suffix='.tmp', delete=False) as stream:
                temporary = stream.name
                json.dump(self.draft, stream, ensure_ascii=False, indent=2)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, str(self.path))
        finally:
            if temporary is not None and os.path.exists(temporary):
                os.unlink(temporary)
        self.saved = self.draft
        self.load_error = None
        self.cancel()


def color_point_scores(hsv_points, ranges):
    points = np.asarray(hsv_points).reshape(-1, 3)
    if not len(points):
        raise RecognitionError('CAL QUALITY')
    scores = {}
    for code, bands in ranges.items():
        selected = np.zeros(len(points), dtype=bool)
        for low, high in bands:
            selected |= np.all((points >= np.array(low)) & (points <= np.array(high)), axis=1)
        scores[code] = float(np.mean(selected))
    return scores


COLOR_CALIBRATION = ColorCalibration()


def color_mask(hsv, code, group='material', draft=False):
    if group == 'material' and not draft:
        from material_circle_fast import material_color_mask
        return material_color_mask(hsv, code, COLOR_CALIBRATION.ranges(group).get(code, []))
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in COLOR_CALIBRATION.ranges(group, draft).get(code, []):
        mask |= cv2.inRange(hsv, np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8))
    return mask


def apply_camera_controls(capture, group='material', draft=False):
    if group is None:
        return
    config = COLOR_CALIBRATION.draft if draft and COLOR_CALIBRATION.active else COLOR_CALIBRATION.saved
    controls = config['groups'][group].get('controls', {})
    if 'exposure' in controls:
        if not capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25) or not capture.set(cv2.CAP_PROP_EXPOSURE, controls['exposure']):
            raise RecognitionError('CONTROL ERROR')
    if 'white_balance' in controls:
        if not capture.set(cv2.CAP_PROP_AUTO_WB, 0) or not capture.set(cv2.CAP_PROP_WB_TEMPERATURE, controls['white_balance']):
            raise RecognitionError('CONTROL ERROR')


def material_top_circles(frame, expected_radius=36, allow_black=False,
                         hough_param2=25, target_color=None, fast_search=False):
    """Require a uniform, centred top colour; reject dark cylinder/shadow bases."""
    hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
    from material_circle_fast import material_edge_candidates
    gray,circles,edge_channels=material_edge_candidates(frame,hsv,hough_param2,
                                                   expected_radius if fast_search else None)
    if circles is None:circles=np.empty((1,0,4),np.float32)
    angles=np.linspace(0,2*np.pi,72,endpoint=False)
    masks={str(code):color_mask(hsv,code,'material') for code in COLOR_CALIBRATION.ranges('material')}
    rows=[]
    for u,v,r,source in circles[0]:
        edge_distance=edge_channels[int(source)]
        # Evaluate the whole perimeter, rather than a short arc on the side wall.
        xs=np.round(float(u)+float(r)*np.cos(angles)).astype(int)
        ys=np.round(float(v)+float(r)*np.sin(angles)).astype(int)
        inside=(xs>=0)&(xs<gray.shape[1])&(ys>=0)&(ys<gray.shape[0])
        if np.mean(inside)<.9:continue
        support=float(np.mean(edge_distance[ys[inside],xs[inside]]<2.5))
        quality=support-(2*abs(float(r)-expected_radius)/expected_radius if expected_radius else 0)
        if quality<.35:continue
        margin=int(np.ceil(float(r)*1.2))+2
        x0,y0=max(0,round(float(u))-margin),max(0,round(float(v))-margin)
        x1,y1=min(gray.shape[1],round(float(u))+margin+1),min(gray.shape[0],round(float(v))+margin+1)
        local_masks={code:mask[y0:y1,x0:x1] for code,mask in masks.items()}
        local_hsv=hsv[y0:y1,x0:x1]
        face=np.zeros((y1-y0,x1-x0),np.uint8)
        local_center=(round(float(u))-x0,round(float(v))-y0)
        cv2.circle(face,local_center,round(float(r)*.85),255,-1)
        area=max(1,cv2.countNonZero(face))
        scores={code:cv2.countNonZero(cv2.bitwise_and(mask,face))/float(area) for code,mask in local_masks.items()}
        from material_circle_fast import black_top_is_valid, black_weak_top_is_valid
        black_valid=allow_black and black_top_is_valid(hsv,float(u),float(v),float(r),support)
        if (allow_black and not black_valid and expected_radius and
                abs(float(r)-expected_radius)<=expected_radius*.2):
            black_valid=black_weak_top_is_valid(hsv,float(u),float(v),float(r),support,
                                              circles[0],edge_channels)
        if black_valid:
            scores['5']=max(scores.get('5',0),.9)
            # Hue on a dark, weakly saturated black face can fall inside red
            # or blue bands. After strong circle/black validation, count only
            # saturated pixels as competing colour evidence on that face.
            neutral_dark = (local_hsv[:,:,1] <= 80) & (local_hsv[:,:,2] <= 65)
            if np.mean(neutral_dark[face > 0]) >= .85:
                for item in scores:
                    if item != '5':
                        competing = local_masks[item].copy()
                        competing[neutral_dark] = 0
                        scores[item] = cv2.countNonZero(cv2.bitwise_and(competing,face))/float(area)
        ranked=sorted((code for code in scores if allow_black or code!='5'),key=scores.get,reverse=True)
        code=ranked[0];coverage=scores[code]
        # V only supplements colours with weak grayscale/reflective edges.
        # Red needs stronger full-edge/face evidence on V; yellow/cyan stay unchanged.
        if source and code not in ('3','4','5'):
            if code!='1' or support<.9 or coverage<.85:continue
        # A black circle may be part of the claw/wheel; opt in only after calibration.
        if code=='5' and not black_valid:continue
        # Reflection/shading can leave much of a real face outside saved S/V bands.
        # Require enough colour evidence and a dominant winner among that evidence.
        evidence=sum(scores[item] for item in ranked)
        if coverage<.35 or coverage/max(evidence,1e-6)<.8 or coverage-scores[ranked[1]]<.2:continue
        moments=cv2.moments(face if code=='5' else cv2.bitwise_and(local_masks[code],face))
        cu,cv=x0+moments['m10']/moments['m00'],y0+moments['m01']/moments['m00']
        if (cu-u)**2+(cv-v)**2>(float(r)*.5)**2:continue
        # Compare a red face with its surroundings only when that ring is also
        # mostly red. A white calibration board can be brighter than a valid
        # dark-red top, so comparing against the whole ring rejects real tops.
        if code=='1':
            ring=np.zeros(face.shape,np.uint8)
            cv2.circle(ring,local_center,round(float(r)*1.16),255,-1)
            cv2.circle(ring,local_center,round(float(r)*1.02),0,-1)
            red_ring=cv2.bitwise_and(local_masks[code],ring)
            face_brightness=np.median(local_hsv[:,:,2][face>0])
            # The darker cylinder base can otherwise form a strong full circle.
            if face_brightness<68:continue
            if (cv2.countNonZero(red_ring)>=cv2.countNonZero(ring)*.5 and
                    face_brightness<=
                    np.percentile(local_hsv[:,:,2][red_ring>0],25)+5):continue
        rows.append(dict(u=float(u),v=float(v),r=float(r),color=code,coverage=coverage,support=support,quality=quality,black_geometry=bool(black_valid)))
    coloured=[row for row in rows if row['color']!='5']
    rows=[row for row in rows if row['color']!='5' or not any(
        (row['u']-other['u'])**2+(row['v']-other['v'])**2 < (row['r']+other['r'])**2
        for other in coloured)]
    # A top face and the larger base rim may have almost the same centre.
    # Keep substantially different radii for the geometry selector below.
    selected=[]
    for row in sorted(rows,key=lambda row:row['quality'],reverse=True):
        if any(row['color']==other['color'] and
            min(row['r'],other['r'])/max(row['r'],other['r'])>=.82 and
            (row['u']-other['u'])**2+(row['v']-other['v'])**2 < (min(row['r'],other['r'])*.75)**2
            for other in selected):continue
        selected.append(row)
    rows=selected
    if target_color is not None:
        allowed={str(c) for c in target_color} if isinstance(target_color,(tuple,list,set)) else {str(target_color)}
        rows=[row for row in rows if str(row['color']) in allowed]
    if expected_radius:
        rows=[row for row in rows if abs(row['r']-expected_radius)<=expected_radius*.2]
    from material_circle_fast import refine_centers, occluded_top_circles
    rows=refine_centers(frame, rows)
    rows.extend(occluded_top_circles(frame,hsv,masks,expected_radius,rows,allow_black,target_color))
    if allow_black and not any(row['color']=='5' for row in rows):
        allowed={str(c) for c in target_color} if isinstance(target_color,(tuple,list,set)) else {str(target_color)}
        if target_color is None or '5' in allowed:
            from material_circle_fast import recover_black_top
            recovered=recover_black_top(frame,hsv,expected_radius,circles[0],edge_channels)
            # Preserve the normal rule: an already validated coloured cap
            # must not also become a black target in the recovery pass.
            rows.extend(row for row in recovered if not any(
                other['color']!='5' and (row['u']-other['u'])**2+(row['v']-other['v'])**2
                < (row['r']+other['r'])**2 for other in rows))
    return sorted(rows,key=lambda row:row['v'])


def working_frame(frame, size=(640, 480)):
    """Centre-crop before uniform resizing; never stretch 16:9 into 4:3.

    Legacy position packets/ROIs use this working coordinate system. Camera
    capture and code recognition retain the original high-resolution frame.
    """
    height, width = frame.shape[:2]
    out_w, out_h = size
    if (height,width)==(2464,3264):
        # Full IMX219 sensor: preserve every edge and uniform geometry.
        scale=min(out_w/width,out_h/height)
        rw,rh=round(width*scale),round(height*scale)
        resized=cv2.resize(frame,(rw,rh),interpolation=cv2.INTER_AREA)
        left,top=(out_w-rw)//2,(out_h-rh)//2
        return cv2.copyMakeBorder(resized,top,out_h-rh-top,left,out_w-rw-left,cv2.BORDER_CONSTANT)
    if width * out_h > height * out_w:
        crop_w = height * out_w // out_h
        left = (width-crop_w)//2
        frame = frame[:, left:left+crop_w]
    elif width * out_h < height * out_w:
        crop_h = width * out_h // out_w
        top = (height-crop_h)//2
        frame = frame[top:top+crop_h]
    return cv2.resize(frame, size, interpolation=cv2.INTER_AREA)


def open_camera(camera, backend=None, group='material', draft=False, size=(640, 480)):
    if group is not None:
        camera = os.getenv('SWUST_COLOR_CAMERA_'+group.upper(), str(camera))
        camera = int(camera) if str(camera).isdigit() else camera
    # IMX219 exposes raw Bayer over V4L2; Argus ISP must convert it to BGR.
    if isinstance(camera, str) and camera.startswith('csi:'):
        sensor = int(camera.split(':', 1)[1])
        # Material and ring recognition share the full sensor. A standalone
        # ungrouped 1080p request remains available for camera diagnostics.
        mode, width, height, fps = ((2, 1920, 1080, 30) if
                                    group is None and size == (1920, 1080)
                                    else (0, 3264, 2464, 21))
        flip = int(os.getenv('SWUST_CSI_FLIP', '0'))
        if sensor < 0 or min(width, height) <= 0 or flip not in range(8):
            raise RecognitionError('CSI CONFIG ERROR')
        camera = (
            'nvarguscamerasrc sensor-id=%d sensor-mode=%d exposurecompensation=%g ! '
            'video/x-raw(memory:NVMM), width=(int)%d, height=(int)%d, '
            'format=(string)NV12, framerate=(fraction)%d/1 ! '
            'nvvidconv flip-method=%d ! '
            'video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! '
            'videoconvert ! video/x-raw, format=(string)BGR ! '
            'appsink max-buffers=1 drop=true sync=false'
        ) % (sensor, mode, float(os.getenv('SWUST_CSI_EXPOSURE_COMPENSATION','-1.3')),
             width, height, fps, flip, width, height)
        backend = cv2.CAP_GSTREAMER
    elif os.name == 'posix' and (isinstance(camera, int) or
            isinstance(camera, str) and camera.startswith('/dev/video')):
        node = '/dev/video%d' % camera if isinstance(camera, int) else camera
        camera = ('v4l2src device=%s ! image/jpeg, width=(int)1920, height=(int)1080 ! '
                  'jpegdec ! videoconvert ! video/x-raw, format=(string)BGR ! '
                  'appsink max-buffers=1 drop=true sync=false') % json.dumps(node)
        backend = cv2.CAP_GSTREAMER
    capture = cv2.VideoCapture(camera) if backend is None else cv2.VideoCapture(camera, backend)
    try:
        if os.name != 'posix' and backend != cv2.CAP_GSTREAMER:
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        apply_camera_controls(capture, group, draft)
        return capture
    except Exception:
        capture.release()
        raise


def task_valid(text):
    if not re.fullmatch(r'[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}', text):
        return False
    a, b, c, d = text.split('+')
    return len(set(a)) == 3 and set(a) == set(c) and set(b) == set(d) == set('123')


def make_frame(kind, text):
    """Same 19-byte transport as STM32; reject oversize rather than truncate."""
    data = text.encode('utf-8')
    if len(data) > 15 or b'\0' in data:
        raise RecognitionError('RESULT TOO LONG')
    payload = data.ljust(15, b'\0')
    checksum = ord(kind)
    for value in payload:
        checksum ^= value
    return bytes([255, ord(kind)]) + payload + bytes([checksum, 254])


def crop_roi(frame, roi):
    if frame is None or frame.size == 0:
        raise RecognitionError('FRAME ERROR')
    if roi is None:
        return frame
    x, y, w, h = roi
    if min(x, y) < 0 or min(w, h) <= 0 or x+w > frame.shape[1] or y+h > frame.shape[0]:
        raise RecognitionError('ROI ERROR')
    return frame[y:y+h, x:x+w]


class StableResult:
    def __init__(self, count=3):
        self.required = count
        self.last = None
        self.count = 0

    def update(self, text):
        self.count = self.count + 1 if text and text == self.last else (1 if text else 0)
        self.last = text
        return text if self.count >= self.required else None


def result(kind, value, confidence=None):
    return {'kind': kind, 'value': value, 'confidence': confidence}


def barcode_views(gray):
    """Preserve narrow bars: no erosion, blur or hard binary threshold."""
    views = [gray]
    scale = min(2.0, 2048.0 / max(gray.shape))
    if scale > 1:
        views.append(cv2.resize(gray, None, fx=scale, fy=scale,
                                interpolation=cv2.INTER_CUBIC))
    views.append(cv2.rotate(views[-1], cv2.ROTATE_90_CLOCKWISE))
    return views


def read_codes(frame, kind, first_valid_task=False):
    values = set()
    if first_valid_task:
        # ZBar is much cheaper than running every OpenCV QR path on 1080p.
        try:
            from pyzbar.pyzbar import decode
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            for obj in decode(gray):
                if (obj.type == 'QRCODE') == (kind == 'qr'):
                    value = obj.data.decode('utf-8', errors='replace').strip()
                    if task_valid(value):
                        return result(kind, value)
        except (ImportError, OSError):
            pass
    if kind == 'qr':
        detector = cv2.QRCodeDetector()
        value, _, _ = detector.detectAndDecode(frame)
        if value:
            values.add(value.strip())
            if first_valid_task and task_valid(value.strip()):
                return result(kind, value.strip())
        if hasattr(detector, 'detectAndDecodeMulti'):
            ok, decoded, _, _ = detector.detectAndDecodeMulti(frame)
            if ok:
                values.update(v.strip() for v in decoded if v.strip())
                if first_valid_task:
                    for value in decoded:
                        if task_valid(value.strip()):
                            return result(kind, value.strip())
    try:
        from pyzbar.pyzbar import decode
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        views = barcode_views(gray) if kind == 'barcode' else [gray]
        for view in views:
            for obj in decode(view):
                if (obj.type == 'QRCODE') == (kind == 'qr'):
                    try:
                        value = obj.data.decode('utf-8').strip()
                        if value:
                            values.add(value)
                    except UnicodeDecodeError:
                        continue
        if kind == 'barcode' and not values:
            # Fall back only after the untouched gray views fail. Never erode bars.
            enhanced = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
            _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            for view in (enhanced, binary):
                view = cv2.copyMakeBorder(view, 16, 16, 32, 32, cv2.BORDER_CONSTANT, value=255)
                for obj in decode(view):
                    if obj.type != 'QRCODE':
                        try:
                            value = obj.data.decode('utf-8').strip()
                            if value:
                                values.add(value)
                        except UnicodeDecodeError:
                            continue
    except (ImportError, OSError):
        if kind == 'barcode':
            raise RecognitionError('ZBAR MISSING')
    # Multiple different codes need a tighter ROI, not an arbitrary first result.
    return result(kind, next(iter(values))) if len(values) == 1 else None


def read_moving_task_qr(frame):
    """Decode a moving task QR with ZBar at at most 960 x 540 pixels."""
    try:
        from pyzbar.pyzbar import ZBarSymbol, decode
    except (ImportError, OSError):
        raise RecognitionError('ZBAR MISSING')
    height, width = frame.shape[:2]
    scale = min(1.0, 960.0 / width, 540.0 / height)
    if scale < 1.0:
        frame = cv2.resize(frame, (int(round(width * scale)),
                                   int(round(height * scale))),
                           interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    for symbol in decode(gray, symbols=[ZBarSymbol.QRCODE]):
        value = symbol.data.decode('utf-8', errors='replace').strip()
        if task_valid(value):
            return result('qr', value)
    return None


def read_shape(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    valid = []
    for contour in contours:
        area = cv2.contourArea(contour)
        x, y, w, h = cv2.boundingRect(contour)
        if area < max(100, frame.shape[0]*frame.shape[1]*0.01):
            continue
        if x <= 1 or y <= 1 or x+w >= frame.shape[1]-1 or y+h >= frame.shape[0]-1:
            continue
        valid.append(contour)
    if len(valid) != 1:
        return None
    contour = valid[0]
    perimeter = cv2.arcLength(contour, True)
    polygon = cv2.approxPolyDP(contour, 0.025*perimeter, True)
    if not cv2.isContourConvex(polygon):
        return None
    n = len(polygon)
    value = None
    if n == 3:
        value = 'TRIANGLE'
    elif n == 4:
        _, (w, h), _ = cv2.minAreaRect(contour)
        fill = cv2.contourArea(contour) / max(w*h, 1)
        if fill > 0.9:
            value = 'SQUARE' if min(w, h)/max(w, h) > 0.9 else 'RECTANGLE'
        else:
            value = 'QUADRILATERAL'
    elif n == 5:
        value = 'PENTAGON'
    elif n == 6:
        value = 'HEXAGON'
    elif n >= 7 and 4*np.pi*cv2.contourArea(contour)/max(perimeter*perimeter, 1) > 0.82:
        value = 'CIRCLE'
    return result('shape', value) if value else None


def read_color(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    scores = {}
    for code in COLOR_CALIBRATION.ranges():
        mask = color_mask(hsv, code)
        scores[code] = cv2.countNonZero(mask)/mask.size
    ranked = sorted(scores, key=scores.get, reverse=True)
    best, second = ranked[:2]
    # The selected ROI must predominantly contain the intended material.
    if scores[best] < 0.55 or scores[best]-scores[second] < 0.15:
        return None
    return result('color', best, scores[best])


def read_text(frame, kind, language='eng+chi_sim'):
    try:
        import pytesseract
        config = '--psm 7'
        if kind == 'digits':
            config += ' -c tessedit_char_whitelist=0123456789'
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # Avoid enlarging a full 1080p frame to 4K for every OCR subprocess.
        scale = min(2.0, 1280.0 / gray.shape[1], 480.0 / gray.shape[0])
        if abs(scale - 1.0) > .01:
            gray = cv2.resize(gray, None, fx=scale, fy=scale,
                              interpolation=cv2.INTER_CUBIC if scale > 1 else cv2.INTER_AREA)
        gray = cv2.copyMakeBorder(gray, 12, 12, 12, 12, cv2.BORDER_CONSTANT, value=255)
        os.environ.setdefault('OMP_THREAD_LIMIT', '1')
        data = pytesseract.image_to_data(gray, lang='eng' if kind == 'digits' else language,
                                       config=config, output_type=pytesseract.Output.DICT, timeout=3)
    except RuntimeError as exc:
        if 'timeout' in str(exc).lower():
            return None  # A slow sample must not abort the entire live test.
        raise RecognitionError('OCR ERROR: ' + str(exc)) from exc
    except (ImportError, OSError) as exc:
        raise RecognitionError('OCR UNAVAILABLE: ' + str(exc)) from exc
    words, scores = [], []
    for text, confidence in zip(data['text'], data['conf']):
        if text.strip():
            score = float(confidence)
            if score < 65:
                return None
            words.append(text.strip())
            scores.append(score/100)
    value = ''.join(words) if kind == 'digits' else ' '.join(words)
    if not value or (kind == 'digits' and not re.fullmatch(r'[0-9]+', value)):
        return None
    return result(kind, value, min(scores))


class ObjectModel:
    """ONNX image classifier for actual 3-D material categories, not silhouettes.

    Config must describe the trained model's preprocessing and ordered labels.
    No model is bundled: predictions require a locally validated classifier.
    """
    def __init__(self, config_path):
        if not config_path or not Path(config_path).is_file():
            raise RecognitionError('3D MODEL NEEDED')
        path = Path(config_path)
        self.config = json.loads(path.read_text(encoding='utf-8'))
        self.labels = self.config['labels']
        if len(self.labels) < 2 or len(set(self.labels)) != len(self.labels):
            raise RecognitionError('3D CONFIG ERROR')
        if any(not re.fullmatch(r'[A-Z0-9_]{1,15}', label) for label in self.labels):
            raise RecognitionError('3D CONFIG ERROR')
        self.net = cv2.dnn.readNetFromONNX(str(path.parent/self.config['model']))

    def recognize(self, frame):
        c = self.config
        image = cv2.resize(frame, tuple(c['size'])).astype(np.float32)
        if c['rgb']:
            image = image[:, :, ::-1]
        image = (image*c['scale'] - np.asarray(c['mean'], np.float32)) / np.asarray(c['std'], np.float32)
        self.net.setInput(np.transpose(image, (2, 0, 1))[None].copy())
        scores = np.asarray(self.net.forward()).reshape(-1)
        if len(scores) != len(self.labels) or not np.isfinite(scores).all():
            raise RecognitionError('3D OUTPUT ERROR')
        if c['output'] == 'logits':
            scores = np.exp(scores-scores.max())
            scores /= scores.sum()
        elif c['output'] != 'probabilities' or np.any(scores < 0) or abs(scores.sum()-1) > 0.02:
            raise RecognitionError('3D OUTPUT ERROR')
        order = np.argsort(scores)
        index = order[-1]
        if scores[index] < c['threshold'] or scores[index]-scores[order[-2]] < c['margin']:
            return None
        return result('object3d', self.labels[index], float(scores[index]))


class Recognizer:
    def __init__(self, model_config=None, language='eng+chi_sim'):
        self.model_config = model_config
        self.language = language
        self.model = None

    def recognize(self, frame, kind):
        if kind in ('qr', 'barcode'):
            return read_codes(frame, kind, getattr(self, 'task_only', False))
        if kind == 'shape':
            return read_shape(frame)
        if kind == 'color':
            return read_color(frame)
        if kind in ('digits', 'text'):
            return read_text(frame, kind, self.language)
        if kind == 'object3d':
            if self.model is None:
                self.model = ObjectModel(self.model_config)
            return self.model.recognize(frame)
        raise RecognitionError('UNKNOWN MODE')


def scan_camera(command, camera='/dev/video1', roi=None, timeout=None,
                model_config=None, language='eng+chi_sim', task_only=False, on_frame=None,
                on_result=None, capture=None):
    kind = 'qr' if task_only else KINDS[command]
    owns_capture = capture is None
    if owns_capture:
        capture = open_camera(camera, group='material' if kind == 'color' else None)
    if not capture.isOpened():
        if owns_capture:
            capture.release()
        raise RecognitionError('CAMERA ERROR')
    recognizer = Recognizer(model_config, language)
    recognizer.task_only = task_only
    # Valid tasks/barcodes return immediately; OCR needs two matching samples.
    stable = StableResult(1 if task_only or kind == 'barcode' else (2 if kind in ('digits', 'text') else 3))
    deadline = time.monotonic()+timeout if timeout is not None else float('inf')
    try:
        while time.monotonic() < deadline:
            ok, frame = capture.read()
            if not ok:
                raise RecognitionError('FRAME ERROR')
            if on_frame is not None:
                on_frame(frame)
            cropped = crop_roi(frame, roi)
            if task_only:
                found = None
                # QR is attempted first; the warm camera normally succeeds on
                # this path. Keep barcode compatibility as a fallback.
                for code_kind in ('qr', 'barcode'):
                    candidate = recognizer.recognize(cropped, code_kind)
                    if candidate and task_valid(candidate['value']):
                        if on_result is not None:
                            on_result(candidate, frame)
                        return candidate, frame
            else:
                found = recognizer.recognize(cropped, kind)
            if stable.update(found['value'] if found else None):
                return found, frame
        raise RecognitionError('NO STABLE RESULT')
    finally:
        if owns_capture:
            capture.release()


def archive_result(found, frame, folder):
    """Save complete text and evidence locally before any limited-size UART reply."""
    import uuid
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    stem = time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]
    image_path = folder/(stem+'.png')
    ok, encoded = cv2.imencode('.png', frame)
    if not ok:
        raise RecognitionError('ARCHIVE ERROR')
    image_path.write_bytes(encoded.tobytes())
    record = dict(found, captured_at=time.strftime('%Y-%m-%dT%H:%M:%S%z'), image=image_path.name)
    (folder/(stem+'.json')).write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding='utf-8')
    return record


# 启用优化（默认通常是True，但建议显式设置）
#cv2.setUseOptimized(True)

# 检查是否已启用优化
#print("优化状态:", cv2.useOptimized())  # 输出应为 True

# 设置线程数为 4（根据 CPU 核心数调整）
#cv2.setNumThreads(4)

# 检查当前线程数
#print("线程数:", cv2.getNumThreads())  # 输出应为 4
A = list("156+123+516+231")  # 15字符任务码缓存
C_1 = None  
C_2 = None  
C_1_loop2 = None
C_2_loop2 = None
cap=None
cap2=None
task_cap=None
roi_params_dingxin=(160,140,320,210)
roi_params = (220,120,200, 140)   # 正下方A3    c1
roi_params1 = (150,300,160,160)  # 左下角A1
roi_params2 = (330, 300, 160,160) # 右下角A2
roi_param_zhuazi=(210,300,220,160)#爪子

def open_startup_serial():
    """Wait for the STM32 USB port; do not restart or send ready while absent."""
    attempts=0
    while True:
        try:
            return serial.Serial(port='/dev/ttyUSB0',baudrate=9600,
                                 bytesize=serial.EIGHTBITS,stopbits=serial.STOPBITS_ONE,
                                 parity=serial.PARITY_NONE,timeout=.1)
        except (OSError,serial.SerialException) as error:
            if attempts%10==0: print('SERIAL startup waiting:',error,flush=True)
            attempts+=1
            time.sleep(1)

ser=open_startup_serial()

FRAME_HEAD = 0xFF
FRAME_TAIL = 0xFE
FRAME_PAYLOAD_SIZE = 15

MSG_TASK = ord('Q')
MSG_POSITION = ord('P')
MSG_VERIFY = ord('V')
MSG_STATUS = ord('S')
MSG_ERROR = ord('E')

# 颜色编号：红1、黄2、蓝3、绿4、黑5、浅蓝6。
# 这些是保守初值，比赛现场应使用采样图调整。

def reboot_jetson():
    """Reboot the device on the parked STM32 maintenance command."""
    print('收到Jetson整机重启指令', flush=True)
    try:
        send_data('rebooting', MSG_STATUS)
        ser.flush()
        subprocess.run(['/bin/systemctl', 'reboot'], check=True, timeout=10)
    except (OSError, subprocess.SubprocessError) as error:
        print('Jetson重启失败: %s' % error, flush=True)
        send_data('REBOOT FAILED', MSG_ERROR)


def vision_restart_sequence(command):
    """Accept only ~VRST:sequenceHEX8:crcHEX4, never a one-byte restart."""
    from binascii import crc_hqx
    match=re.fullmatch(r'~VRST:([0-9A-F]{8}):([0-9A-F]{4})',command)
    if match is None:
        return None
    body=('VRST:'+match.group(1)).encode('ascii')
    if crc_hqx(body,0xFFFF)!=int(match.group(2),16):
        return None
    return int(match.group(1),16)


def restart_program():
    """Release camera sessions before replacing this process."""
    global cap, cap2, task_cap
    print("收到视觉重启指令，释放相机后等待20秒重启...", flush=True)
    released=set()
    for capture in (cap, cap2, task_cap):
        if capture is not None and id(capture) not in released:
            released.add(id(capture))
            capture.release()
    cap=cap2=task_cap=None
    time.sleep(20)
    python = sys.executable
    os.execl(python, python, *sys.argv)


def _infer_message_type(data):
    if re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", data):
        return MSG_TASK
    if data == "987654321":
        return MSG_VERIFY
    if re.fullmatch(r"\d{9,}", data):
        return MSG_POSITION
    return MSG_ERROR




def send_data(data, message_type=None):
    """
    发送固定长度帧：FF | TYPE | DATA[15] | XOR | FE。
    """
    if message_type is None:
        message_type = _infer_message_type(data)
    encoded = data.encode('ascii', errors='replace')[:FRAME_PAYLOAD_SIZE]
    payload = encoded.ljust(FRAME_PAYLOAD_SIZE, b'\x00')
    checksum = message_type
    for value in payload:
        checksum ^= value
    data_packet = bytes([FRAME_HEAD, message_type]) + payload + bytes([checksum, FRAME_TAIL])
    ser.write(data_packet)
    print(f"发送: {data_packet}") 



_serial_pending = ''


def receive_data():
    """非阻塞式接收数据"""
    global _serial_pending
    if ser.in_waiting > 0:
        _serial_pending += ser.readline().decode('ascii', errors='ignore')
    _serial_pending = _serial_pending.lstrip('\r\n ')
    if _serial_pending.startswith(('~','&')):
        if '\n' not in _serial_pending:
            if len(_serial_pending) > 32:
                _serial_pending = ''
            return None
        data, _serial_pending = _serial_pending.split('\n', 1)
        return data.strip()
    if _serial_pending:
        if _serial_pending.startswith('e') and len(_serial_pending) < 3:
            return None
        count = 3 if _serial_pending.startswith('end') else 1
        data, _serial_pending = _serial_pending[:count], _serial_pending[count:]
        return data
    return None



def wait_and_receive_data():
    """等待1秒钟接收15字符任务码"""
    global A
    start_time = time.time()
    while time.time() - start_time < 1:
        data = receive_data()
        if data and len(data) == 15:
            A = list(data)
            print(f"接收到的数据: {data}")
            print(f"已存储到数组A: {A}")
            return
    print("等待1秒钟未接收到数据，重新开始...")



# 获取颜色名称（共享函数）
def get_color_name(bgr_val):
    """
    根据BGR值判断颜色，仅支持红、绿、蓝三种颜色。
    """
    pixel = np.uint8([[bgr_val]])
    hsv = cv2.cvtColor(pixel, cv2.COLOR_BGR2HSV)[0, 0]
    code = classify_hsv_roi(pixel)
    names = {"1": "Red", "2": "Yellow", "3": "Blue",
             "4": "Green", "5": "Black", "6": "LightBlue"}
    return names.get(code, "Unknown"), code




def classify_hsv_roi(bgr_roi, shape_mask=None, min_coverage=0.04, group='material'):
    """在指定ROI内进行六色分类，shape_mask可用于排除背景。"""
    if bgr_roi is None or bgr_roi.size == 0:
        return "0"
    hsv = cv2.cvtColor(bgr_roi, cv2.COLOR_BGR2HSV)
    if shape_mask is None:
        shape_mask = np.full(hsv.shape[:2], 255, dtype=np.uint8)
    valid_pixels = max(1, cv2.countNonZero(shape_mask))
    scores = {}
    for code in COLOR_CALIBRATION.ranges(group):
        combined = color_mask(hsv, code, group)
        scores[code] = cv2.countNonZero(cv2.bitwise_and(combined, shape_mask))
    ranked = sorted(scores, key=scores.get, reverse=True)
    code, second = ranked[:2]
    return code if scores[code]/valid_pixels >= min_coverage and (scores[code]-scores[second])/valid_pixels >= 0.02 else "0"


    
def legacy_run_erweima():
    global A
    #if not ser.is_open:
        #ser.open()
    print(f"串口已打开，执行二维码检测任务...")
    
    cap0 = open_camera("/dev/video1",cv2.CAP_V4L2, group=None)
    if not cap0.isOpened():
        print("无法打开摄像头")
        send_data("摄像头打开失败")
        return

    # 初始化状态变量
    consistent_count = 0
    last_data = None
    last_valid_data = None

    try:
        while True:
            ret, frame = cap0.read()
            if not ret:
                print("无法接收帧，退出...")
                send_data("帧读取错误")
                break

            # 使用pyzbar解码（转换为灰度图提高识别率）
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            decoded_objects = decode(gray)

            current_data = None
            
            # 处理所有检测到的二维码
            for obj in decoded_objects:
                try:
                    data = obj.data.decode('utf-8').strip()
                    if re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", data):
                        current_data = data
                        break
                except:
                    continue

            if current_data:
                print(f"检测到二维码数据: {current_data}")

                # 连续相同数据验证
                if current_data == last_data:
                    consistent_count += 1
                else:
                    consistent_count = 1
                    last_data = current_data

                # 连续3次相同则确认有效
                if consistent_count >= 3:
                    A = list(current_data)  # 存储到全局数组A
                    print(f"解析二维码数据到数组 A: {A}")
                    
                    # 第二批应与第一批为同一组颜色，仅顺序不同。
                    if set(current_data[0:3]) != set(current_data[8:11]):
                        print(f"任务码两批颜色集不一致: {current_data}")
                        consistent_count = 0
                        continue
                    send_data(current_data, MSG_TASK)
                    last_valid_data = current_data
                    break

            # 显示检测画面（原代码注释掉了，这里保持相同处理）

    finally:
        # 确保资源释放
        cap0.release()
        pass  # Production runs without GUI.
        if last_valid_data is None:
            send_data("二维码数据错误")


    
def prepare_raw_camera(reopen=False):
    """Warm the material camera; discard failed sessions so retries can reopen."""
    global cap
    if reopen and cap is not None:
        cap.release()
        cap=None
    if cap is None or not cap.isOpened():
        if cap is not None:
            cap.release()
            cap=None
        capture = open_camera('/dev/video0', cv2.CAP_V4L2, group='material')
        try:
            if not capture.isOpened():
                raise RecognitionError('CAMERA ERROR')
            # Let Argus exposure settle once, then reuse the live capture.
            for _ in range(12):
                ok,frame=capture.read()
                if not ok or frame is None:
                    raise RecognitionError('FRAME ERROR')
        except Exception:
            capture.release()
            raise
        cap=capture


def read_raw_frame(capture):
    if capture is None or not capture.isOpened():
        raise RecognitionError('CAMERA ERROR')
    ok, frame = capture.read()
    if not ok or frame is None:
        raise RecognitionError('FRAME ERROR')
    if frame.shape[:2] in ((1080,1920),(2464,3264)):
        return working_frame(frame)
    if frame.shape[:2] != (480, 640):
        raise RecognitionError('RAW FRAME SIZE')
    return frame


def load_height_vision_config():
    """Use the saved, verified ground map for every raw-zone request."""
    path = Path(os.getenv('SWUST_GEOMETRY_CONFIG',
                str(Path(__file__).resolve().parent/'calibration_workflow.json')))
    try:
        data=json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError, TypeError) as exc:
        raise RecognitionError('RAW NEED CAL') from exc
    config=data.get('height_grasp')
    if (not config or config.get('mapping_source')!='measured_plane' or
            config.get('pixel_input')!='undistorted' or not data.get('plane')):
        raise RecognitionError('RAW NEED CAL')
    return config


def run_height_grasp_target(color, height_mm=None, allowed_colors=None):
    """Locate a top circle on the undistorted frame and map its height.

    ``height_mm`` is the optional top height above ground. The STM32 packet and
    its configured gripper descent stays unchanged; only outgoing U/V move to
    the equivalent pixel on the MCU's compiled reference-height plane.
    """
    config=load_height_vision_config()
    if allowed_colors:
        from raw_color_first import pending_circles
        allowed_colors=tuple(str(c) for c in allowed_colors)
        color=allowed_colors[0]
    tracked_colour=None
    search_state={}  # No search policy is carried into the next grasp request.
    target_height=resolve_height_grasp(config,color,height_mm)
    matrix=np.asarray(config['camera_matrix'],dtype=float)
    distortion=np.asarray(config['distortion'],dtype=float)
    prepare_raw_camera()
    capture=cap
    # Identical to cv2.undistort for this fixed 640x480 calibration, but the
    # Cache across requests; a changed saved calibration invalidates the map.
    map_x,map_y=undistort_maps(matrix,distortion)
    started=time.monotonic()
    capture_seconds=detect_seconds=0.0
    frame_count=empty_count=unstable_count=0
    outside_count=0
    last_outside_log=started-1
    previous=None
    centers=[]
    missed=0
    # The rotating material may take longer than a fixed timeout to enter view.
    # Wait for this colour's stable top circle; never reuse a previous position.
    while True:
        tick=time.monotonic()
        frame=cv2.remap(read_raw_frame(capture),map_x,map_y,cv2.INTER_LINEAR)
        capture_seconds+=time.monotonic()-tick
        frame_count+=1
        region_cache={}  # Rebuilt for every fresh image, including recovery.
        # All colours use the measured top-face size. Small red marks or a
        # large coloured ground rim must not become a grasp target.
        expected_radius=36
        tick=time.monotonic()
        if allowed_colors:
            rows=pending_circles(frame,allowed_colors,material_top_circles,color_mask,
                                 expected_radius,previous,tracked_colour,missed,search_state)
            viable=[]
            for candidate in rows:
                candidate_colour=str(candidate['color'])
                if not candidate_region_is_full(frame,candidate,candidate_colour,color_mask,region_cache):
                    continue
                try:
                    candidate_height=resolve_height_grasp(config,candidate_colour,height_mm)
                    bu,bv=center_bias(config,candidate_colour,candidate['u'],candidate['v'])
                    pose=compensated_pose(config,candidate['u']+bu,candidate['v']+bv,
                                          height_mm=candidate_height,input_undistorted=True)
                    if pose['correction_x_mm'] or pose['correction_y_mm']:
                        pu,pv=pixel_for_body_xy_at_reference(config,pose['x_mm'],pose['y_mm'])
                    else:
                        pu,pv=pixel_at_reference_height(config,candidate['u']+bu,candidate['v']+bv,candidate_height)
                    if not 0<=round(pu)<=639 or not 0<=round(pv)<=479:continue
                    solve_height_grasp(config,round(pu),round(pv))
                except GraspDistanceError:
                    outside_count+=1
                    continue  # Other pending colours may already be reachable.
                viable.append(candidate)
            rows=viable
        else:
            rows=target_circles(frame,color,material_top_circles,color_mask,
                               expected_radius,previous,
                               force_full=missed>=2)
        detect_seconds+=time.monotonic()-tick
        if not rows:
            empty_count+=1
            centers=[]
            missed+=1
            if missed>=2: previous=None
            continue
        if allowed_colors and previous is not None:
            same_colour=[r for r in rows if str(r['color'])==tracked_colour]
            if same_colour:rows=same_colour
            else:previous=None;centers=[]
        if previous is not None:
            row=min(rows,key=lambda r:(r['u']-previous[0])**2+(r['v']-previous[1])**2)
            if (row['u']-previous[0])**2+(row['v']-previous[1])**2>8**2:
                centers=[]
                missed+=1
                if missed>=2: previous=None
                continue
        else:
            row=select_top_candidate(rows,config)
        if allowed_colors:
            color=str(row['color'])
            if color!=tracked_colour:
                centers=[];previous=None
            tracked_colour=color
            target_height=resolve_height_grasp(config,color,height_mm)
        if not allowed_colors and not candidate_region_is_full(frame,row,color,color_mask,region_cache):
            centers=[]
            missed+=1
            if missed>=2: previous=None
            continue
        missed=0
        uv=np.array([row['u'],row['v']],dtype=float)
        if previous is not None and np.linalg.norm(uv-previous)<=3:
            centers.append(uv)
        else:
            unstable_count+=1
            centers=[uv]
        previous=uv
        # Colour, full top face and circle geometry are already checked above.
        # Two adjacent stable centres avoid waiting through most of a turn.
        if len(centers)>=2:
            averaged=np.mean(centers,axis=0)
            detected_u,detected_v=float(averaged[0]),float(averaged[1])
            bias_u,bias_v=center_bias(config,color,detected_u,detected_v)
            corrected_u,corrected_v=detected_u+bias_u,detected_v+bias_v
            try:
                solved=compensated_pose(config,corrected_u,corrected_v,height_mm=target_height,
                                        input_undistorted=True)
                if solved['correction_x_mm'] or solved['correction_y_mm']:
                    output_u,output_v=pixel_for_body_xy_at_reference(config,solved['x_mm'],solved['y_mm'])
                else:
                    output_u,output_v=pixel_at_reference_height(config,corrected_u,corrected_v,target_height)
                packet_u,packet_v=round(output_u),round(output_v)
                if not 0<=packet_u<=639 or not 0<=packet_v<=479:
                    # A visible edge target can map outside the MCU's pixel domain.
                    # Wait for an encodable observation; never clip the XY mapping.
                    outside_count+=1
                    now=time.monotonic()
                    if now-last_outside_log>=1:
                        print('RAW_SKIP color=%s reason=HEIGHT_PIXEL_RANGE detected=%.1f,%.1f encoded=%d,%d' %
                              (color,detected_u,detected_v,packet_u,packet_v),flush=True)
                        last_outside_log=now
                    previous=None; centers=[]
                    continue
                # Check what the unchanged MCU formula will calculate after pixel rounding.
                encoded=solve_height_grasp(config,packet_u,packet_v,input_undistorted=True)
            except GraspDistanceError as exc:
                # Wait for this colour to rotate into reach. Discard the old
                # seed so a different reachable position can be acquired.
                outside_count+=1
                now=time.monotonic()
                if now-last_outside_log>=1:
                    print('RAW_RETRY color=%s reason=PUSH_RANGE detail=%s' % (color,exc),flush=True)
                    last_outside_log=now
                previous=None; centers=[]; missed=0
                continue
            error=np.hypot(encoded['x_mm']-solved['x_mm'],encoded['y_mm']-solved['y_mm'])
            if error>2:
                raise RecognitionError('HEIGHT MAP ERROR')
            print('RAW circle: U=%.1f V=%.1f bias=%.1f,%.1f top=%.1f sent=%d,%d XY error=%.2f mm push=%.1f yaw=%.1f lift=%.1f' %
                  (detected_u,detected_v,bias_u,bias_v,target_height,packet_u,packet_v,error,
                   encoded['push_mm'],encoded['yaw_deg'],encoded['lift_mm']),flush=True)
            print('RAW_TIMING color=%s total_ms=%.0f frames=%d capture_ms=%.0f detect_ms=%.0f empty=%d unstable=%d outside=%d' %
                  (color,(time.monotonic()-started)*1000,frame_count,
                   capture_seconds*1000,detect_seconds*1000,empty_count,unstable_count,outside_count),flush=True)
            try:
                from material_center_calibration import queue_raw_observation
                queue_raw_observation(frame,dict(color=str(color),u=detected_u,v=detected_v,
                    radius=float(row['r']),quality=float(row.get('quality',0)),
                    packet_u=int(packet_u),packet_v=int(packet_v),
                    push_mm=float(encoded['push_mm']),yaw_deg=float(encoded['yaw_deg'])),
                    str(Path(__file__).resolve().parent/'raw_target_captures'))
            except Exception as exc:
                print('RAW archive skipped:',exc,flush=True)
            # F identifies a response to a pending-colour request. Legacy
            # single-colour replies retain 0, so mixed program versions cannot
            # mistake a station/tray detection for this mode's raw grasp.
            send_data('%04d%04d%s%s'%(packet_u,packet_v,color,'F' if allowed_colors else '0'),MSG_POSITION)
            return


def run_wukuaiyuanxin_1():
    """第一圈物块定标（普通圆形）- 单检测区域版"""
    global cap
    if cap is None or not cap.isOpened():
        raise RecognitionError('CAMERA ERROR')
    apply_camera_controls(cap, "material")
    
    # 用户配置参数
    
    # 进站偏差可让顶面靠近图像边缘；使用完整工作画面，保留原坐标标定。
    detection_area = [0, 0, 640, 480]
    # 完整传感器缩放后，当前顶面半径约37像素。
    circle_params = {'min_radius': 26, 'max_radius': 50, 'param1': 25, 'param2': 25}
    stability_settings = {
        'threshold': 4,
        'max_pixel_move': 8,
        'color_stable_threshold': 4,
        'color_confidence': 0.7
    }
    timeout_settings = {'timeout_ms': 100}
    kernel_size = 3
    
    # 初始化变量
    kernel = np.ones((kernel_size, kernel_size), np.uint8)
    stable_count = 0
    first_center = None
    last_detection_time = None
    color_history = []
    final_color = None
    last_radius = 0  # 添加radius变量存储
    last_color_code = None
    observations=[]
    identity_jump=False
    acquisition=[]
    acquisition_frames=0  # 添加color_code变量存储
    
    def detect_stacking_and_color(frame):
        nonlocal last_radius, last_color_code, identity_jump, acquisition_frames
        candidates=material_top_circles(frame,36)
        identity_jump=False
        if first_center is None:
            acquisition_frames+=1
            acquisition.extend(candidates)
            if acquisition_frames<3 or not acquisition:return None,None,None
            seed=min(acquisition,key=lambda row:row['v'])
            candidates=[row for row in candidates if row['color']==seed['color'] and
                (row['u']-seed['u'])**2+(row['v']-seed['v'])**2<=8**2]
        if first_center is not None:
            identity_jump=any(row['color']==last_color_code and
                (row['u']-first_center[0])**2+(row['v']-first_center[1])**2>8**2
                for row in candidates)
            candidates=[row for row in candidates if
                (row['u']-first_center[0])**2+(row['v']-first_center[1])**2<=8**2 and
                row['color']==last_color_code]
            candidates.sort(key=lambda row:(row['u']-first_center[0])**2+(row['v']-first_center[1])**2)
        if not candidates:return None,None,None
        row=candidates[0]
        center=(round(row['u']),round(row['v']))
        last_radius=round(row['r']);last_color_code=row['color']
        return f"{center[0]:04}{center[1]:04}{last_color_code}{last_radius:01}",center,last_color_code

    deadline=time.monotonic()+3
    while True:
        if time.monotonic()>=deadline: raise RecognitionError('RAW TIMEOUT')
        frame = read_raw_frame(cap)
        
        # 绘制检测区域
        x, y, w, h = detection_area
        cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
        
        current_time = cv2.getTickCount()
        data, current_center, current_color = detect_stacking_and_color(frame)
        if identity_jump and not data: observations=[]
        observations.append(current_center if data else None)
        observations=observations[-8:]
        
        if data and current_color:
            last_detection_time = current_time
            color_history.append(current_color)
            
            if first_center is None:
                first_center = current_center
                stable_count = 1
            else:
                distance = np.sqrt((current_center[0] - first_center[0])**2 + 
                                 (current_center[1] - first_center[1])**2)
                if distance < stability_settings['max_pixel_move']:
                    stable_count += 1
                else:
                    stable_count = 1
                    first_center = current_center
                    color_history = []
            
            stable_count=sum(point is not None for point in observations)
            if len(color_history) >= stability_settings['color_stable_threshold']:
                color_counter = defaultdict(int)
                for color in color_history:
                    color_counter[color] += 1
                
                most_common_color = max(color_counter.items(), key=lambda x: x[1])[0]
                confidence = color_counter[most_common_color] / len(color_history)
                
                if confidence >= stability_settings['color_confidence']:
                    final_color = most_common_color
                    print(f"颜色识别稳定: {most_common_color} (置信度: {confidence:.2f})")
            
            if (stable_count >= stability_settings['threshold'] and 
                final_color is not None):
                # 使用保存的last_radius和last_color_code变量
                points=[point for point in observations if point is not None]
                current_center=tuple(int(round(value)) for value in np.median(points,axis=0))
                formatted_data = f"{current_center[0]:04}{current_center[1]:04}{final_color}{last_radius:01}"
                send_data(formatted_data)
                print(f"发送的物块数据: {formatted_data}")
                C_1 = final_color
                break
        else:
            # Restart consecutive confirmation but retain identity/radius.
            stable_count = 0
            observations = []
            color_history = []
            final_color = None
        
    
    pass  # Production runs without GUI.
    return C_1



def run_wukuaiyuanxin_2():
    """第一圈物块定标（普通圆形）- 单检测区域版"""
    global cap
    if cap is None or not cap.isOpened():
        raise RecognitionError('CAMERA ERROR')
    apply_camera_controls(cap, "material")
    
    # 用户配置参数
    
    # 任务3/4只返回转入物块的颜色，沿用1080p顶面尺寸并扩大微调容差。
    detection_area = [0, 0, 640, 480]
    circle_params = {'min_radius': 26, 'max_radius': 50, 'param1': 25, 'param2': 25}
    stability_settings = {
        'threshold': 15,
        'max_pixel_move': 10,
        'color_stable_threshold': 15,
        'color_confidence': 0.7
    }
    timeout_settings = {'timeout_ms': 1000}
    kernel_size = 3
    
    # 初始化变量
    kernel = np.ones((kernel_size, kernel_size), np.uint8)
    stable_count = 0
    first_center = None
    last_detection_time = None
    color_history = []
    final_color = None
    last_radius = 0  # 添加radius变量存储
    last_color_code = None  # 添加color_code变量存储
    
    def detect_stacking_and_color(frame):
        nonlocal last_radius, last_color_code
        x, y, w, h = detection_area
        roi_img = frame[y:y+h, x:x+w]
        
        gray = cv2.cvtColor(roi_img, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (9, 9), 2, 2)
        
        circles = cv2.HoughCircles(
            gray, cv2.HOUGH_GRADIENT, 1, 20,
            param1=circle_params['param1'],
            param2=circle_params['param2'],
            minRadius=circle_params['min_radius'],
            maxRadius=circle_params['max_radius']
        )
        
        if circles is not None:
            circles = np.uint16(np.around(circles))
            for i in circles[0, :]:
                center = (int(i[0]) + x, int(i[1]) + y)
                radius = int(i[2])
                last_radius = radius  # 保存半径值
                
                mask = np.zeros_like(gray)
                cv2.circle(mask, (i[0], i[1]), radius, 255, -1)
                hsv_img = cv2.cvtColor(roi_img, cv2.COLOR_BGR2HSV)
                
                # 颜色识别逻辑
                red_mask = color_mask(hsv_img, '1', 'material')
                green_mask = color_mask(hsv_img, '4', 'material')
                blue_mask = color_mask(hsv_img, '3', 'material')
                
                # 形态学操作
                red_mask = cv2.erode(red_mask, kernel, iterations=1)
                red_mask = cv2.dilate(red_mask, kernel, iterations=2)
                green_mask = cv2.erode(green_mask, kernel, iterations=2)
                green_mask = cv2.dilate(green_mask, kernel, iterations=6)
                blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
                blue_mask = cv2.dilate(blue_mask, kernel, iterations=3)
                
                # 计算颜色区域面积
                red_area = cv2.countNonZero(cv2.bitwise_and(red_mask, mask))
                green_area = cv2.countNonZero(cv2.bitwise_and(green_mask, mask))
                blue_area = cv2.countNonZero(cv2.bitwise_and(blue_mask, mask))
                
                color_code = classify_hsv_roi(roi_img, mask)
                if color_code == "0":
                    return None, None, None
                
                last_color_code = color_code  # 保存颜色代码
                formatted_data = f"{center[0]:04}{center[1]:04}{color_code}{radius:01}"
                return formatted_data, center, color_code
        return None, None, None
    
    while True:
        frame = read_raw_frame(cap)
        
        # 绘制检测区域
        x, y, w, h = detection_area
        cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
        
        current_time = cv2.getTickCount()
        data, current_center, current_color = detect_stacking_and_color(frame)
        
        if data and current_color:
            last_detection_time = current_time
            color_history.append(current_color)
            
            if first_center is None:
                first_center = current_center
                stable_count = 1
            else:
                distance = np.sqrt((current_center[0] - first_center[0])**2 + 
                                 (current_center[1] - first_center[1])**2)
                if distance < stability_settings['max_pixel_move']:
                    stable_count += 1
                else:
                    stable_count = 1
                    first_center = current_center
                    color_history = []
            
            if len(color_history) >= stability_settings['color_stable_threshold']:
                color_counter = defaultdict(int)
                for color in color_history:
                    color_counter[color] += 1
                
                most_common_color = max(color_counter.items(), key=lambda x: x[1])[0]
                confidence = color_counter[most_common_color] / len(color_history)
                
                if confidence >= stability_settings['color_confidence']:
                    final_color = most_common_color
                    print(f"颜色识别稳定: {most_common_color} (置信度: {confidence:.2f})")
            
            if (stable_count >= stability_settings['threshold'] and 
                final_color is not None):
                # 使用保存的last_radius和last_color_code变量
                formatted_data = f"{current_center[0]:04}{current_center[1]:04}{final_color}{last_radius:01}"
                #send_data(formatted_data)
                print(f"检测转过来的第二个物块数据: {formatted_data}")
                C_2 = final_color
                break
        else:
            if last_detection_time is not None:
                elapsed_time = (current_time - last_detection_time) / cv2.getTickFrequency() * 1000
                if elapsed_time > timeout_settings['timeout_ms']:
                    print("物块检测丢失，清除稳定状态后重新识别")
                    stable_count = 0
                    first_center = None
                    last_detection_time = None
                    color_history = []
                    final_color = None
        
    
    pass  # Production runs without GUI.
    return C_2




def run_wukuaiyuanxin_xuanzequyu(i, yanse):  ##第一圈物块定标（普通圆形）
    global cap
    # 新增颜色阈值定义（来自ceshi022001.py），增加红色阈值并合并
    kernel = np.ones((3, 3), np.uint8)
    
    if i == 1:
        roi_params_xuanze = (220, 120, 200, 140)   # 正下方A3
    elif i == 3:
        roi_params_xuanze = (80, 300, 200, 160)  # 左下角A1c
    elif i == 2:
        roi_params_xuanze = (320, 300, 200, 160) # 右下角A2
    elif i == 0:
        roi_params_xuanze = (210, 300, 220, 160) # 爪子识别区域
        
    def detect_stacking_and_color(frame, loop_radius=(35, 45), roi=roi_params_xuanze):
        """修改后的颜色识别逻辑"""
        roi_img = frame[roi[1]:roi[1] + roi[3], roi[0]:roi[0] + roi[2]]
        gray = cv2.cvtColor(roi_img, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (9, 9), 2, 2)
        circles = cv2.HoughCircles(
            gray, 
            cv2.HOUGH_GRADIENT, 
            1, 
            20, 
            param1=25, 
            param2=25, 
            minRadius=loop_radius[0], 
            maxRadius=loop_radius[1]
        )

        if circles is not None:
            circles = np.uint16(np.around(circles))
            for i in circles[0, :]:
                center = (i[0] + roi[0], i[1] + roi[1])
                radius = i[2]

                # 使用HSV颜色空间进行颜色识别
                mask = np.zeros_like(gray)
                cv2.circle(mask, (i[0], i[1]), radius, 255, -1)
                hsv_img = cv2.cvtColor(roi_img, cv2.COLOR_BGR2HSV)
                
                # 创建颜色掩膜，合并红色阈值
                red_mask = color_mask(hsv_img, '1', 'material')
                green_mask = color_mask(hsv_img, '4', 'material')
                blue_mask = color_mask(hsv_img, '3', 'material')

                # 形态学操作
                red_mask = cv2.erode(red_mask, kernel, iterations=1)
                red_mask = cv2.dilate(red_mask, kernel, iterations=2)
                green_mask = cv2.erode(green_mask, kernel, iterations=2)
                green_mask = cv2.dilate(green_mask, kernel, iterations=6)
                blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
                blue_mask = cv2.dilate(blue_mask, kernel, iterations=3)

                # 计算颜色区域面积
                red_area = cv2.countNonZero(cv2.bitwise_and(red_mask, mask))
                green_area = cv2.countNonZero(cv2.bitwise_and(green_mask, mask))
                blue_area = cv2.countNonZero(cv2.bitwise_and(blue_mask, mask))
                
                color_code = classify_hsv_roi(roi_img, mask)
                if color_code == "0":
                    return None, None

                formatted_data = f"{center[0]:04}{center[1]:04}{color_code}{radius:01}"
                return formatted_data, center
        return None, None

    # Release the preceding material capture before reopening.
    if cap is not None:
        cap.release()
    cap = open_camera("/dev/video0", cv2.CAP_V4L2, group="material")
    if cap is None or not cap.isOpened():
        raise RecognitionError('CAMERA ERROR')
        
    apply_camera_controls(cap, "material")
    stability_threshold = 20
    stable_count = 0
    last_center = None
    last_detection_time = None  # 记录上次成功检测的时间
    timeout_ms = 300  # 超时时间100毫秒

    while True:
        frame = read_raw_frame(cap)

        current_time = cv2.getTickCount()  # 获取当前时间戳
        data, current_center = detect_stacking_and_color(frame)

        if data and data[8] == yanse:  # 只有当颜色匹配时才处理
            last_detection_time = current_time  # 更新最后检测时间
            
            if last_center is not None:
                distance = np.sqrt((current_center[0] - last_center[0])**2 + 
                             (current_center[1] - last_center[1])**2)
                if distance < 10:
                    stable_count += 1
                else:
                    stable_count = 1  # 位置变化过大，重置计数
            else:
                stable_count = 1  # 第一次检测
            
            last_center = current_center
            
            if stable_count >= stability_threshold:
                send_data("987654321")
                print(f"判断物块颜色确实是{yanse}，稳定，发送的物块数据: 987654321")
                break
        else:
            # 检查是否超时（100ms内没有检测到）
            if last_detection_time is not None:
                elapsed_time = (current_time - last_detection_time) / cv2.getTickFrequency() * 1000  # 毫秒
                if elapsed_time > timeout_ms:
                    print("检测超时，跳过本次识别")
                    continue  # 跳过本次识别但不重置stable_count
            
            # 如果没有超时或者从未检测到过，保持stable_count不变
            # 注意：这里不重置stable_count = 0
        # 显示图像（可选）

    # 释放摄像头资源
    cap.release()
    pass  # Production runs without GUI.



def run_wukuaiyuanxin_A(expected_colors):
    global A1, A2, A3
    global cap
    
    # 颜色阈值定义
    kernel = np.ones((3, 3), np.uint8)

    def detect_color_only(frame, roi):
        """只检测颜色，不进行圆形识别"""
        try:
            roi_img = frame[roi[1]:roi[1]+roi[3], roi[0]:roi[0]+roi[2]]
            hsv_img = cv2.cvtColor(roi_img, cv2.COLOR_BGR2HSV)
            
            # 颜色检测
            red_mask = color_mask(hsv_img, '1', 'material')
            green_mask = color_mask(hsv_img, '4', 'material')
            blue_mask = color_mask(hsv_img, '3', 'material')

            # 形态学操作
            red_mask = cv2.erode(red_mask, kernel, iterations=1)
            red_mask = cv2.dilate(red_mask, kernel, iterations=2)
            green_mask = cv2.erode(green_mask, kernel, iterations=2)
            green_mask = cv2.dilate(green_mask, kernel, iterations=5)
            blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
            blue_mask = cv2.dilate(blue_mask, kernel, iterations=2)

            color_code = classify_hsv_roi(roi_img)
            if color_code == "0":
                return None, None

            formatted_data = f"00000000{color_code}00"  # X和Y坐标设为0，半径设为0
            return formatted_data, (0, 0)  # 返回固定中心点
        except Exception as e:
            raise RecognitionError('RAW COLOR ERROR') from e
        return None, None

    def stable_detect(roi, single_timeout_ms=200):
        """持续检测直到成功，每次检测尝试最多single_timeout_ms毫秒"""
        while True:
            start_time = cv2.getTickCount()
            detected = False
            
            # 单次检测循环
            while True:
                current_time = cv2.getTickCount()
                elapsed_time = (current_time - start_time) / cv2.getTickFrequency() * 1000
                
                # 检查是否超时
                if elapsed_time > single_timeout_ms:
                    print(f"单次检测超时 ({single_timeout_ms}ms)，重新开始检测")
                    break
                    
                frame = read_raw_frame(cap)
                    
                data, _ = detect_color_only(frame, roi)
                
                if data:
                    print(f"发送的物块数据: {data}")
                    print(f"本次检测时间为: {elapsed_time}ms")
                    elapsed_time=0
                    return data[8]  # 返回颜色代码
                    
                
                time.sleep(0.01)  # 适当的延迟防止CPU占用过高

    # 主流程
    if cap is None or not cap.isOpened():
        raise RecognitionError('CAMERA ERROR')
        
    try:
        apply_camera_controls(cap, "material")

        # 检测A1和A2，直到成功为止
        A1 = stable_detect(roi_params1)
        time.sleep(0.1)
        A2 = stable_detect(roi_params2)
        
        # 如果颜色相同则重新检测一次
        if A1 == A2:
            print("两个区域颜色相同，重新检测...")
            time.sleep(0.2)
            A1 = stable_detect(roi_params1)
            time.sleep(0.1)
            A2 = stable_detect(roi_params2)
        
        # 转盘上为当前批次的三种颜色，用任务码集合排除第三种。
        all_colors = set(expected_colors)
        detected_colors = {A1, A2}
        remaining_colors = all_colors - detected_colors
        A3 = remaining_colors.pop() if len(remaining_colors) == 1 else None
        
        return A1, A2, A3
        
    except KeyboardInterrupt:
        print("检测被用户中断")
        return None, None, None
    except Exception as e:
        print(f"主流程发生错误: {e}")
        return None, None, None
    finally:
        pass  # Production runs without GUI.


        
def main_logic_loop1():
    global C_1, C_2
    global INDEX
    global INDEX1
    global INDEX2
    """完整主逻辑（来自ceshi1.py改进）"""
    #A1=run_wukuaiyuanxin_A1()
    #A2=run_wukuaiyuanxin_A2()
    #A3=run_wukuaiyuanxin_A3()
    A1,A2,A3=run_wukuaiyuanxin_A(A[0:3])
    print(f"快速扫描结果 - A1:{A1},A2: {A2}, A3: {A3}")
    # 判断旋转方向
    is_clockwise = (A1 == C_1)
    B = [A3, A2, A1] if is_clockwise else [A3, A2, A1]
    B1 = [A2, A1, A3] if is_clockwise else [A1, A3, A2]
    B2 = [A1, A3, A2] if is_clockwise else [A2, A1, A3]
    for index,element in enumerate(B):
        if element ==A[0]:
            print(f"任务码的第一个数字在位置{index+1}")
            INDEX=index+1
    for index1,element1 in enumerate(B1):
        if element1 ==A[1]:
            print(f"任务码的第二个数字在位置{index1+1}")
            INDEX1=index1+1
    for index2,element2 in enumerate(B2):
        if element2 ==A[2]:
            print(f"任务码的第三个数字在位置{index2+1}")
            INDEX2=index2+1
    print(f"当前B数组: {B}，旋转方向:逆时针") if is_clockwise else print(f"当前B数组: {B}，旋转方向:顺时针")
    data=f"{INDEX}{INDEX1}{INDEX2}456789"
    send_data(data)
    print(f"已发送数据{INDEX}{INDEX1}{INDEX2}456789")



def LOOP1():
    global C_1,C_2
    C_2=run_wukuaiyuanxin_2()
    if C_1 != C_2:
        print("不相等，开始检测")
        main_logic_loop1()
    else:
        print("相等，开始循环")
        # 持续检测直到颜色变化
        while True:
            C_2=run_wukuaiyuanxin_2()
            if C_2 is not None and C_2 != C_1:
                print("不相等，开始检测")
                main_logic_loop1()
                break
            time.sleep(0.1)  # 降低CPU占用



def main_logic_loop2():
    global C_1_loop2, C_2_loop2
    global INDEX_loop2
    global INDEX1_loop2
    global INDEX2_loop2
    """完整主逻辑（来自ceshi1.py改进）"""
    #A1=run_wukuaiyuanxin_A1()
    #A2=run_wukuaiyuanxin_A2()
    #A3=run_wukuaiyuanxin_A3()
    A1,A2,A3=run_wukuaiyuanxin_A(A[8:11])
    print(f"快速扫描结果 - A1:{A1},A2: {A2}, A3: {A3}")
    # 判断旋转方向
    is_clockwise = (A1 == C_1_loop2)
    B = [A3, A2, A1] if is_clockwise else [A3, A2, A1]
    B1 = [A2, A1, A3] if is_clockwise else [A1, A3, A2]
    B2 = [A1, A3, A2] if is_clockwise else [A2, A1, A3]
    for index,element in enumerate(B):
        if element ==A[8]:
            print(f"任务码的第一个数字在位置{index+1}")
            INDEX_loop2=index+1
    for index1,element1 in enumerate(B1):
        if element1 ==A[9]:
            print(f"任务码的第二个数字在位置{index1+1}")
            INDEX1_loop2=index1+1
    for index2,element2 in enumerate(B2):
        if element2 ==A[10]:
            print(f"任务码的第三个数字在位置{index2+1}")
            INDEX2_loop2=index2+1
    print(f"当前B数组: {B}，旋转方向:逆时针") if is_clockwise else print(f"当前B数组: {B}，旋转方向:顺时针")
    data=f"{INDEX_loop2}{INDEX1_loop2}{INDEX2_loop2}456789"
    send_data(data)
    print(f"已发送数据{INDEX_loop2}{INDEX1_loop2}{INDEX2_loop2}456789")



def LOOP2():
    global C_1_loop2,C_2_loop2
    C_2_loop2=run_wukuaiyuanxin_2()
    if C_1_loop2 != C_2_loop2:
        print("不相等，开始检测")
        main_logic_loop2()
    else:
        print("相等，开始循环")
        # 持续检测直到颜色变化
        while True:
            C_2_loop2=run_wukuaiyuanxin_2()
            if C_2_loop2 is not None and C_2_loop2 != C_1_loop2:
                print("不相等，开始检测")
                main_logic_loop2()
                break
            time.sleep(0.1)  # 降低CPU占用



def detect_boundary_line():
    global cap2
    if not cap2.isOpened():
        print("无法打开摄像头")
        return
    
    # 设置摄像头分辨率
    cap2.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap2.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    apply_camera_controls(cap2, "ring")
    
    # 参数配置
    canny_threshold1 = 50
    canny_threshold2 = 150
    hough_threshold = 20
    min_line_length = 140
    max_line_gap = 10
    roi_top = 0.1    # ROI区域顶部边界
    roi_bottom = 0.9  # ROI区域底部边界
    roi_left = 0.1    # ROI区域左侧边界
    roi_right = 0.9   # ROI区域右侧边界
    variance_threshold = 1.0  # 方差容忍阈值(角度平方)
    max_attempts = 10  # 最大尝试次数
    
    attempt_count = 0
    while attempt_count < max_attempts:
        angle_results = []  # 存储三次有效检测的结果
        
        # 收集三次有效检测
        while len(angle_results) < 3:
            ret, frame = cap2.read()
            if not ret:
                print("无法读取帧")
                continue
                
            # 图像处理流程
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            height, width = gray.shape
            roi = gray[int(height*roi_top):int(height*roi_bottom), 
                      int(width*roi_left):int(width*roi_right)]
            blurred = cv2.GaussianBlur(roi, (5, 5), 0)
            edges = cv2.Canny(blurred, canny_threshold1, canny_threshold2)
            
            # 直线检测
            lines = cv2.HoughLinesP(edges, 1, np.pi/180, threshold=hough_threshold,
                                  minLineLength=min_line_length, maxLineGap=max_line_gap)
            
            if lines is not None:
                angles = []
                weights = []
                for line in lines:
                    x1, y1, x2, y2 = line[0]
                    angle = np.arctan2(y2 - y1, x2 - x1)
                    angles.append(angle)
                    weights.append(np.sqrt((x2-x1)**2 + (y2-y1)**2))  # 线段长度作为权重
                
                if angles:
                    # 计算加权平均角度
                    total_weight = sum(weights)
                    avg_angle_rad = sum(a*w for a, w in zip(angles, weights)) / total_weight
                    avg_angle_deg = np.degrees(avg_angle_rad)
                    angle_results.append(avg_angle_deg)
                    print(f"第 {len(angle_results)} 次有效检测 - 角度: {avg_angle_deg:.2f}°")
            
            time.sleep(0.05)
        
        # 计算方差
        if len(angle_results) == 3:
            variance = np.var(angle_results)
            print(f"本次检测方差: {variance:.2f} (阈值: {variance_threshold})")
            
            if variance <= variance_threshold:
                # 方差在容忍范围内，计算最终角度
                final_angle = round(np.mean(angle_results), 1) - 2.0  # 减去0.7度校准值
                final_angle = max(-9.9, min(9.9, final_angle))
                
                # 准备发送数据
                sign = 1 if final_angle >= 0 else 0
                abs_angle = abs(final_angle)
                integer_part = int(abs_angle)
                decimal_part = int(round(abs_angle * 10)) % 10
                data_str = f"000000{sign}{integer_part}{decimal_part}"
                #data_str = f"000000000"
                send_data(data_str)
                print(f"角度稳定，发送数据: {data_str}，平均角度: {final_angle}°")
                return
            else:
                print("角度波动过大，重新检测...")
                attempt_count += 1
        else:
            print("未能收集到3次有效检测，重新尝试...")
            attempt_count += 1
    
    # 达到最大尝试次数仍未获得稳定结果
    send_data("000000004")  # 发送全零数据表示检测失败
    print("达到最大尝试次数仍未获得稳定角度，发送默认数据")



def run_sehuanyuanxin2():  # 初赛放物块的时候，色环第一次定标的程序（地上的圆形）
    global cap2
    # 红色双阈值范围
    kernel = np.ones((3, 3), np.uint8)

    # 检测区域参数
    center_x, center_y = 320, 240
    square_side = 433
    square_side1 = 222
    square_side2 = 240
    half_side = square_side // 2
    half_side1 = square_side1 // 2
    half_side2 = square_side2 // 2

    # 初始化摄像头
    if not cap2.isOpened():
        print("无法读取摄像头帧")
        return
    cap2.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap2.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    apply_camera_controls(cap2, "ring")

    # 稳定性检测参数（调整为更宽松的条件）
    POSITION_STABLE_THRESHOLD = 10   # 位置稳定阈值(像素)
    COLOR_STABLE_THRESHOLD = 5       # 颜色稳定所需出现次数（非连续）
    COLOR_CONFIDENCE = 0.5           # 颜色置信度要求
    FRAME_WINDOW_SIZE = 15           # 检测窗口大小
    TIMEOUT_MS = 200                 # 单次检测超时(毫秒)
    TOTAL_TIMEOUT = 8.0              # 总超时时间(秒)

    # 初始化变量
    start_time = time.time()
    last_detection_time = None
    frame_count = 0
    
    # 颜色检测相关变量
    color_stats = {code: {"count": 0, "positions": []} for code in COLOR_CALIBRATION.ranges("ring")}
    confirmed_color = None
    confirmed_position = None
    
    # 位置稳定性检测
    position_history = []
    position_stable_count = 0

    while True:
        ret, frame = cap2.read()
        if not ret:
            print("无法读取摄像头帧")
            break

        current_time = cv2.getTickCount()
        frame_count += 1
        
        # 图像处理流程
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        filtered_img = cv2.GaussianBlur(gray, (3, 3), 0)
        circles = cv2.HoughCircles(filtered_img,
                                cv2.HOUGH_GRADIENT, dp=1, minDist=30,
                                param1=50, param2=30,
                                minRadius=35, maxRadius=38)

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        red_mask = color_mask(hsv, '1', 'ring')
        green_mask = color_mask(hsv, '4', 'ring')
        blue_mask = color_mask(hsv, '3', 'ring')

        # 形态学操作
        red_mask = cv2.erode(red_mask, kernel, iterations=1)
        red_mask = cv2.dilate(red_mask, kernel, iterations=2)
        green_mask = cv2.erode(green_mask, kernel, iterations=2)
        green_mask = cv2.dilate(green_mask, kernel, iterations=6)
        blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
        blue_mask = cv2.dilate(blue_mask, kernel, iterations=3)

        if circles is not None:
            circles = np.round(circles[0, :]).astype("int")
            for (x, y, r) in circles:
                # 检查是否在有效区域内
                if not (center_x - half_side <= x <= center_x + half_side and
                        center_y - half_side1 <= y <= center_y + half_side2):
                    continue

                x = np.clip(x, 0, frame.shape[1] - 1)
                y = np.clip(y, 0, frame.shape[0] - 1)

                # 创建圆形掩膜
                mask = np.zeros_like(gray)
                cv2.circle(mask, (x, y), int(1.4 * r), 255, -1)

                # 计算各颜色区域面积
                red_area = cv2.countNonZero(cv2.bitwise_and(red_mask, mask))
                green_area = cv2.countNonZero(cv2.bitwise_and(green_mask, mask))
                blue_area = cv2.countNonZero(cv2.bitwise_and(blue_mask, mask))

                current_color = classify_hsv_roi(frame, mask, group="ring")
                if current_color == "0":
                    continue
                selected_mask = cv2.bitwise_and(color_mask(hsv, current_color, "ring"), mask)
                max_area = cv2.countNonZero(selected_mask)
                if max_area == 0:
                    continue
                
                # 确定当前颜色
                
                # 更新检测时间
                last_detection_time = current_time
                
                # 记录颜色统计信息（只保留最近FRAME_WINDOW_SIZE次）
                color_stats[current_color]["count"] += 1
                color_stats[current_color]["positions"].append((x, y))
                if len(color_stats[current_color]["positions"]) > FRAME_WINDOW_SIZE:
                    color_stats[current_color]["positions"].pop(0)
                
                # 打印调试信息
                masked = cv2.bitwise_and(hsv, hsv, mask=mask)
                avg_hsv = cv2.mean(hsv, mask=selected_mask)[:3]
                print(f"帧 {frame_count}: 检测到颜色 {current_color}，坐标 ({x}, {y})，HSV: H={avg_hsv[0]:.1f}, S={avg_hsv[1]:.1f}, V={avg_hsv[2]:.1f}")
                
                # 检查是否有颜色达到稳定条件
                for color in COLOR_CALIBRATION.ranges("ring"):
                    if (color_stats[color]["count"] >= COLOR_STABLE_THRESHOLD and
                        len(color_stats[color]["positions"]) >= 3 and
                        color_stats[color]["count"]/frame_count >= COLOR_CONFIDENCE):
                        
                        # 计算该颜色的平均坐标
                        avg_x = int(np.mean([p[0] for p in color_stats[color]["positions"]]))
                        avg_y = int(np.mean([p[1] for p in color_stats[color]["positions"]]))
                        
                        confirmed_color = color
                        confirmed_position = (avg_x, avg_y)
                        print(f"颜色 {color} 已达到稳定条件，平均坐标 ({avg_x}, {avg_y})")
                        break
                
                # 位置稳定性检测（基于确认颜色的坐标）
                if confirmed_color is not None:
                    current_pos = (x, y) if current_color == confirmed_color else confirmed_position
                    position_history.append(current_pos)
                    
                    # 只保留最近几次位置记录
                    if len(position_history) > 5:
                        position_history.pop(0)
                    
                    # 检查位置是否稳定
                    if len(position_history) >= 3:
                        distances = [
                            np.sqrt((position_history[i][0]-position_history[i-1][0])**2 + 
                                   (position_history[i][1]-position_history[i-1][1])**2)
                            for i in range(1, len(position_history))
                        ]
                        
                        if all(d < POSITION_STABLE_THRESHOLD for d in distances):
                            position_stable_count += 1
                        else:
                            position_stable_count = max(0, position_stable_count - 1)
                
                # 达到稳定阈值后发送数据
                if (confirmed_color is not None and 
                    position_stable_count >= 3):
                    
                    formatted_data = f"{confirmed_position[0]:04}{confirmed_position[1]:04}{confirmed_color}"
                    send_data(formatted_data)
                    print(f"最终结果: 颜色 {confirmed_color} 稳定坐标 {confirmed_position}")
                    return confirmed_color
                
                break  # 只处理第一个检测到的圆形
        else:
            # 检查是否超时
            if last_detection_time is not None:
                elapsed_time = (current_time - last_detection_time) / cv2.getTickFrequency() * 1000
                if elapsed_time > TIMEOUT_MS:
                    print(f"帧 {frame_count}: 检测超时，跳过本次识别")
                    continue
            
        # 总超时检测
        if time.time() - start_time > TOTAL_TIMEOUT:
            # 如果有候选颜色但未完全稳定，仍然尝试输出
            if confirmed_color is not None:
                avg_x = int(np.mean([p[0] for p in color_stats[confirmed_color]["positions"]]))
                avg_y = int(np.mean([p[1] for p in color_stats[confirmed_color]["positions"]]))
                formatted_data = f"{avg_x:04}{avg_y:04}{confirmed_color}"
                send_data(formatted_data)
                print(f"超时结果: 颜色 {confirmed_color} 坐标 ({avg_x}, {avg_y})")
                return confirmed_color
            else:
                # 找出出现次数最多的颜色
                best_color = max(color_stats.items(), key=lambda x: x[1]["count"])[0]
                if color_stats[best_color]["count"] > 0:
                    avg_x = int(np.mean([p[0] for p in color_stats[best_color]["positions"]]))
                    avg_y = int(np.mean([p[1] for p in color_stats[best_color]["positions"]]))
                    formatted_data = f"{avg_x:04}{avg_y:04}{best_color}"
                    send_data(formatted_data)
                    print(f"超时备用结果: 颜色 {best_color} 坐标 ({avg_x}, {avg_y})")
                    return best_color
                else:
                    send_data("000000004")
                    print("检测超时，发送默认信号")
                    return "4"
        
        time.sleep(0.02)



def run_sehuanyuanxin2_centered():  # 初赛放物块的时候，色环第二次定标的程序（地上的圆形）
    global cap2
    # 红色双阈值范围
    kernel = np.ones((3, 3), np.uint8)

    center_x, center_y = 960, 540
    square_side = 500
    square_side1 = 500
    square_side2 = 500
    half_side = square_side // 2
    half_side1 = square_side1 // 2
    half_side2 = square_side2 // 2

    if not cap2.isOpened():
        print("无法读取摄像头帧")
        return

    cap2.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap2.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    apply_camera_controls(cap2, "ring")

    start_time = time.time()
    last_detection_time = None  # 记录上次成功检测的时间
    timeout_ms = 300  # 超时时间300毫秒
    
    # 稳定性检测相关变量
    stable_count = 0  # 位置稳定计数
    color_stable_count = 0  # 颜色稳定计数
    last_center = None  # 上次检测到的中心点
    first_center = None  # 第一次检测到的中心点
    color_history = []  # 颜色历史记录
    final_color = None  # 最终确定的颜色
    last_radius = 0  # 最后检测到的半径
    
    # 稳定性参数配置
    STABLE_THRESHOLD = 3  # 位置稳定阈值(帧数)
    COLOR_STABLE_THRESHOLD = 3  # 颜色稳定阈值(帧数)
    COLOR_CONFIDENCE = 0.7  # 颜色置信度阈值
    MAX_PIXEL_MOVE = 10  # 最大允许移动像素(因分辨率更高)

    while True:
        ret, frame = cap2.read()
        if not ret:
            print("无法读取摄像头帧")
            break

        current_time = cv2.getTickCount()  # 获取当前时间戳
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        filtered_img = cv2.GaussianBlur(gray, (3, 3), 0)
        circles = cv2.HoughCircles(filtered_img,
                                cv2.HOUGH_GRADIENT, dp=1, minDist=30,
                                param1=50, param2=30,
                                minRadius=160, maxRadius=165)

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        red_mask = color_mask(hsv, '1', 'ring')
        green_mask = color_mask(hsv, '4', 'ring')
        blue_mask = color_mask(hsv, '3', 'ring')

        red_mask = cv2.erode(red_mask, kernel, iterations=1)
        red_mask = cv2.dilate(red_mask, kernel, iterations=2)
        green_mask = cv2.erode(green_mask, kernel, iterations=2)
        green_mask = cv2.dilate(green_mask, kernel, iterations=6)
        blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
        blue_mask = cv2.dilate(blue_mask, kernel, iterations=3)

        if circles is not None:
            circles = np.round(circles[0, :]).astype("int")
            for (x, y, r) in circles:
                if not (center_x - half_side <= x <= center_x + half_side and
                        center_y - half_side1 <= y <= center_y + half_side2):
                    continue

                x = np.clip(x, 0, frame.shape[1] - 1)
                y = np.clip(y, 0, frame.shape[0] - 1)

                mask = np.zeros_like(gray)
                cv2.circle(mask, (x, y), int(1.4 * r), 255, -1)

                red_area = cv2.countNonZero(cv2.bitwise_and(red_mask, mask))
                green_area = cv2.countNonZero(cv2.bitwise_and(green_mask, mask))
                blue_area = cv2.countNonZero(cv2.bitwise_and(blue_mask, mask))

                current_color = classify_hsv_roi(frame, mask, group="ring")
                if current_color == "0":
                    continue
                selected_mask = cv2.bitwise_and(color_mask(hsv, current_color, "ring"), mask)
                max_area = cv2.countNonZero(selected_mask)
                if max_area == 0:
                    print("检测到无效颜色区域（HSV全为0），跳过...")
                    continue
                
                # 更新检测时间
                last_detection_time = current_time
                current_center = (x, y)
                last_radius = r  # 记录半径
                
                # 确定当前颜色
                
                avg_hsv = cv2.mean(hsv, mask=selected_mask)[:3]
                
                if avg_hsv[0] == 0 and avg_hsv[1] == 0 and avg_hsv[2] == 0:
                    print(f"检测到无效{current_color}区域（HSV全为0），跳过...")
                    continue
                
                print(f"检测到颜色 {current_color}，HSV值: H={avg_hsv[0]:.1f}, S={avg_hsv[1]:.1f}, V={avg_hsv[2]:.1f}")
                
                # 记录颜色历史
                color_history.append(current_color)
                
                # 位置稳定性检测
                if first_center is None:
                    first_center = current_center
                    stable_count = 1
                else:
                    distance = np.sqrt((current_center[0] - first_center[0])**2 + 
                                     (current_center[1] - first_center[1])**2)
                    if distance < MAX_PIXEL_MOVE:
                        stable_count += 1
                    else:
                        stable_count = 1
                        first_center = current_center
                        color_history = []  # 位置变化大时清空颜色历史
                
                # 颜色稳定性检测
                if len(color_history) >= COLOR_STABLE_THRESHOLD:
                    # 统计颜色出现频率
                    from collections import defaultdict
                    color_counter = defaultdict(int)
                    for color in color_history:
                        color_counter[color] += 1
                    
                    # 找出出现次数最多的颜色
                    most_common_color = max(color_counter.items(), key=lambda x: x[1])[0]
                    confidence = color_counter[most_common_color] / len(color_history)
                    
                    # 如果置信度达标，确定最终颜色
                    if confidence >= COLOR_CONFIDENCE:
                        final_color = most_common_color
                        print(f"颜色识别稳定: {final_color} (置信度: {confidence:.2f})")
                
                # 达到稳定阈值后发送数据
                if (stable_count >= STABLE_THRESHOLD and 
                    final_color is not None):
                    formatted_data = f"{current_center[0]:04}{current_center[1]:04}{final_color}"
                    send_data(formatted_data)
                    print(f"稳定坐标发送: {formatted_data}")
                    return
        else:
            # 检查是否超时（200ms内没有检测到）
            if last_detection_time is not None:
                elapsed_time = (current_time - last_detection_time) / cv2.getTickFrequency() * 1000  # 毫秒
                if elapsed_time > timeout_ms:
                    print("检测超时，跳过本次识别")
                    continue  # 跳过本次识别但不重置stable_count
            
        # 总超时检测（8秒）
        if time.time() - start_time > 8.0:
            send_data("000000004")
            print("检测超时，发送默认信号")
            break
            
        time.sleep(0.05)



def run_maduoyuanxin2():  # 初赛放物块的时候，色环第一次定标的程序（地上的圆形）
    global cap2
    # 红色双阈值范围
    kernel = np.ones((3, 3), np.uint8)

    # 检测区域参数
    center_x, center_y = 320, 240
    square_side = 600
    square_side1 = 200
    square_side2 = 300
    half_side = square_side // 2
    half_side1 = square_side1 // 2
    half_side2 = square_side2 // 2

    # 初始化摄像头
    if not cap2.isOpened():
        print("无法读取摄像头帧")
        return
    cap2.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap2.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    apply_camera_controls(cap2, "ring")

    # 稳定性检测参数（调整为更宽松的条件）
    POSITION_STABLE_THRESHOLD = 10   # 位置稳定阈值(像素)
    COLOR_STABLE_THRESHOLD = 5       # 颜色稳定所需出现次数（非连续）
    COLOR_CONFIDENCE = 0.5           # 颜色置信度要求
    FRAME_WINDOW_SIZE = 15           # 检测窗口大小
    TIMEOUT_MS = 200                 # 单次检测超时(毫秒)
    TOTAL_TIMEOUT = 8.0              # 总超时时间(秒)

    # 初始化变量
    start_time = time.time()
    last_detection_time = None
    frame_count = 0
    
    # 颜色检测相关变量
    color_stats = {code: {"count": 0, "positions": []} for code in COLOR_CALIBRATION.ranges("ring")}
    confirmed_color = None
    confirmed_position = None
    
    # 位置稳定性检测
    position_history = []
    position_stable_count = 0

    while True:
        ret, frame = cap2.read()
        if not ret:
            print("无法读取摄像头帧")
            break

        current_time = cv2.getTickCount()
        frame_count += 1
        
        # 图像处理流程
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        filtered_img = cv2.GaussianBlur(gray, (3, 3), 0)
        circles = cv2.HoughCircles(filtered_img,
                                cv2.HOUGH_GRADIENT, dp=1, minDist=30,
                                param1=50, param2=30,
                                minRadius=20, maxRadius=27)

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        red_mask = color_mask(hsv, '1', 'ring')
        green_mask = color_mask(hsv, '4', 'ring')
        blue_mask = color_mask(hsv, '3', 'ring')

        # 形态学操作
        red_mask = cv2.erode(red_mask, kernel, iterations=1)
        red_mask = cv2.dilate(red_mask, kernel, iterations=2)
        green_mask = cv2.erode(green_mask, kernel, iterations=2)
        green_mask = cv2.dilate(green_mask, kernel, iterations=6)
        blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
        blue_mask = cv2.dilate(blue_mask, kernel, iterations=3)

        if circles is not None:
            circles = np.round(circles[0, :]).astype("int")
            for (x, y, r) in circles:
                # 检查是否在有效区域内
                if not (center_x - half_side <= x <= center_x + half_side and
                        center_y - half_side1 <= y <= center_y + half_side2):
                    continue

                x = np.clip(x, 0, frame.shape[1] - 1)
                y = np.clip(y, 0, frame.shape[0] - 1)

                # 创建圆形掩膜
                mask = np.zeros_like(gray)
                cv2.circle(mask, (x, y), int(1.4 * r), 255, -1)

                # 计算各颜色区域面积
                red_area = cv2.countNonZero(cv2.bitwise_and(red_mask, mask))
                green_area = cv2.countNonZero(cv2.bitwise_and(green_mask, mask))
                blue_area = cv2.countNonZero(cv2.bitwise_and(blue_mask, mask))

                current_color = classify_hsv_roi(frame, mask, group="ring")
                if current_color == "0":
                    continue
                selected_mask = cv2.bitwise_and(color_mask(hsv, current_color, "ring"), mask)
                max_area = cv2.countNonZero(selected_mask)
                if max_area == 0:
                    continue
                
                # 确定当前颜色
                
                # 更新检测时间
                last_detection_time = current_time
                
                # 记录颜色统计信息（只保留最近FRAME_WINDOW_SIZE次）
                color_stats[current_color]["count"] += 1
                color_stats[current_color]["positions"].append((x, y))
                if len(color_stats[current_color]["positions"]) > FRAME_WINDOW_SIZE:
                    color_stats[current_color]["positions"].pop(0)
                
                # 打印调试信息
                masked = cv2.bitwise_and(hsv, hsv, mask=mask)
                avg_hsv = cv2.mean(hsv, mask=selected_mask)[:3]
                print(f"帧 {frame_count}: 检测到颜色 {current_color}，坐标 ({x}, {y})，HSV: H={avg_hsv[0]:.1f}, S={avg_hsv[1]:.1f}, V={avg_hsv[2]:.1f}")
                
                # 检查是否有颜色达到稳定条件
                for color in COLOR_CALIBRATION.ranges("ring"):
                    if (color_stats[color]["count"] >= COLOR_STABLE_THRESHOLD and
                        len(color_stats[color]["positions"]) >= 3 and
                        color_stats[color]["count"]/frame_count >= COLOR_CONFIDENCE):
                        
                        # 计算该颜色的平均坐标
                        avg_x = int(np.mean([p[0] for p in color_stats[color]["positions"]]))
                        avg_y = int(np.mean([p[1] for p in color_stats[color]["positions"]]))
                        
                        confirmed_color = color
                        confirmed_position = (avg_x, avg_y)
                        print(f"颜色 {color} 已达到稳定条件，平均坐标 ({avg_x}, {avg_y})")
                        break
                
                # 位置稳定性检测（基于确认颜色的坐标）
                if confirmed_color is not None:
                    current_pos = (x, y) if current_color == confirmed_color else confirmed_position
                    position_history.append(current_pos)
                    
                    # 只保留最近几次位置记录
                    if len(position_history) > 5:
                        position_history.pop(0)
                    
                    # 检查位置是否稳定
                    if len(position_history) >= 3:
                        distances = [
                            np.sqrt((position_history[i][0]-position_history[i-1][0])**2 + 
                                   (position_history[i][1]-position_history[i-1][1])**2)
                            for i in range(1, len(position_history))
                        ]
                        
                        if all(d < POSITION_STABLE_THRESHOLD for d in distances):
                            position_stable_count += 1
                        else:
                            position_stable_count = max(0, position_stable_count - 1)
                
                # 达到稳定阈值后发送数据
                if (confirmed_color is not None and 
                    position_stable_count >= 4):
                    
                    formatted_data = f"{confirmed_position[0]:04}{confirmed_position[1]:04}{confirmed_color}"
                    send_data(formatted_data)
                    print(f"最终结果: 颜色 {confirmed_color} 稳定坐标 {confirmed_position}")
                    return confirmed_color
                
                break  # 只处理第一个检测到的圆形
        else:
            # 检查是否超时
            if last_detection_time is not None:
                elapsed_time = (current_time - last_detection_time) / cv2.getTickFrequency() * 1000
                if elapsed_time > TIMEOUT_MS:
                    print(f"帧 {frame_count}: 检测超时，跳过本次识别")
                    continue
            
        # 总超时检测
        if time.time() - start_time > TOTAL_TIMEOUT:
            # 如果有候选颜色但未完全稳定，仍然尝试输出
            if confirmed_color is not None:
                avg_x = int(np.mean([p[0] for p in color_stats[confirmed_color]["positions"]]))
                avg_y = int(np.mean([p[1] for p in color_stats[confirmed_color]["positions"]]))
                formatted_data = f"{avg_x:04}{avg_y:04}{confirmed_color}"
                send_data(formatted_data)
                print(f"超时结果: 颜色 {confirmed_color} 坐标 ({avg_x}, {avg_y})")
                return confirmed_color
            else:
                # 找出出现次数最多的颜色
                best_color = max(color_stats.items(), key=lambda x: x[1]["count"])[0]
                if color_stats[best_color]["count"] > 0:
                    avg_x = int(np.mean([p[0] for p in color_stats[best_color]["positions"]]))
                    avg_y = int(np.mean([p[1] for p in color_stats[best_color]["positions"]]))
                    formatted_data = f"{avg_x:04}{avg_y:04}{best_color}"
                    send_data(formatted_data)
                    print(f"超时备用结果: 颜色 {best_color} 坐标 ({avg_x}, {avg_y})")
                    return best_color
                else:
                    send_data("000000004")
                    print("检测超时，发送默认信号")
                    return "4"
        
        time.sleep(0.02)



def run_maduoyuanxin2_centered():  # 初赛放物块的时候，色环第二次定标的程序（地上的圆形）
    global cap2
    # 红色双阈值范围
    kernel = np.ones((3, 3), np.uint8)

    center_x, center_y = 320, 240
    square_side = 150
    square_side1 = 150
    square_side2 = 150
    half_side = square_side // 2
    half_side1 = square_side1 // 2
    half_side2 = square_side2 // 2

    if not cap2.isOpened():
        print("无法读取摄像头帧")
        return

    cap2.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap2.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    apply_camera_controls(cap2, "ring")

    start_time = time.time()
    last_detection_time = None  # 记录上次成功检测的时间
    timeout_ms = 200  # 超时时间300毫秒
    
    # 稳定性检测相关变量
    stable_count = 0  # 位置稳定计数
    color_stable_count = 0  # 颜色稳定计数
    last_center = None  # 上次检测到的中心点
    first_center = None  # 第一次检测到的中心点
    color_history = []  # 颜色历史记录
    final_color = None  # 最终确定的颜色
    last_radius = 0  # 最后检测到的半径
    
    # 稳定性参数配置
    STABLE_THRESHOLD = 5  # 位置稳定阈值(帧数)
    COLOR_STABLE_THRESHOLD = 5  # 颜色稳定阈值(帧数)
    COLOR_CONFIDENCE = 0.7  # 颜色置信度阈值
    MAX_PIXEL_MOVE = 10  # 最大允许移动像素(因分辨率更高)

    while True:
        ret, frame = cap2.read()
        if not ret:
            print("无法读取摄像头帧")
            break

        current_time = cv2.getTickCount()  # 获取当前时间戳
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        filtered_img = cv2.GaussianBlur(gray, (3, 3), 0)
        circles = cv2.HoughCircles(filtered_img,
                                cv2.HOUGH_GRADIENT, dp=1, minDist=30,
                                param1=50, param2=30,
                                minRadius=20, maxRadius=27)

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        red_mask = color_mask(hsv, '1', 'ring')
        green_mask = color_mask(hsv, '4', 'ring')
        blue_mask = color_mask(hsv, '3', 'ring')

        red_mask = cv2.erode(red_mask, kernel, iterations=1)
        red_mask = cv2.dilate(red_mask, kernel, iterations=2)
        green_mask = cv2.erode(green_mask, kernel, iterations=2)
        green_mask = cv2.dilate(green_mask, kernel, iterations=6)
        blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
        blue_mask = cv2.dilate(blue_mask, kernel, iterations=3)

        if circles is not None:
            circles = np.round(circles[0, :]).astype("int")
            for (x, y, r) in circles:
                if not (center_x - half_side <= x <= center_x + half_side and
                        center_y - half_side1 <= y <= center_y + half_side2):
                    continue

                x = np.clip(x, 0, frame.shape[1] - 1)
                y = np.clip(y, 0, frame.shape[0] - 1)

                mask = np.zeros_like(gray)
                cv2.circle(mask, (x, y), int(1.4 * r), 255, -1)

                red_area = cv2.countNonZero(cv2.bitwise_and(red_mask, mask))
                green_area = cv2.countNonZero(cv2.bitwise_and(green_mask, mask))
                blue_area = cv2.countNonZero(cv2.bitwise_and(blue_mask, mask))

                current_color = classify_hsv_roi(frame, mask, group="ring")
                if current_color == "0":
                    continue
                selected_mask = cv2.bitwise_and(color_mask(hsv, current_color, "ring"), mask)
                max_area = cv2.countNonZero(selected_mask)
                if max_area == 0:
                    print("检测到无效颜色区域（HSV全为0），跳过...")
                    continue
                
                # 更新检测时间
                last_detection_time = current_time
                current_center = (x, y)
                last_radius = r  # 记录半径
                
                # 确定当前颜色
                
                avg_hsv = cv2.mean(hsv, mask=selected_mask)[:3]
                
                if avg_hsv[0] == 0 and avg_hsv[1] == 0 and avg_hsv[2] == 0:
                    print(f"检测到无效{current_color}区域（HSV全为0），跳过...")
                    continue
                
                print(f"检测到颜色 {current_color}，HSV值: H={avg_hsv[0]:.1f}, S={avg_hsv[1]:.1f}, V={avg_hsv[2]:.1f}")
                
                # 记录颜色历史
                color_history.append(current_color)
                
                # 位置稳定性检测
                if first_center is None:
                    first_center = current_center
                    stable_count = 1
                else:
                    distance = np.sqrt((current_center[0] - first_center[0])**2 + 
                                     (current_center[1] - first_center[1])**2)
                    if distance < MAX_PIXEL_MOVE:
                        stable_count += 1
                    else:
                        stable_count = 1
                        first_center = current_center
                        color_history = []  # 位置变化大时清空颜色历史
                
                # 颜色稳定性检测
                if len(color_history) >= COLOR_STABLE_THRESHOLD:
                    # 统计颜色出现频率
                    from collections import defaultdict
                    color_counter = defaultdict(int)
                    for color in color_history:
                        color_counter[color] += 1
                    
                    # 找出出现次数最多的颜色
                    most_common_color = max(color_counter.items(), key=lambda x: x[1])[0]
                    confidence = color_counter[most_common_color] / len(color_history)
                    
                    # 如果置信度达标，确定最终颜色
                    if confidence >= COLOR_CONFIDENCE:
                        final_color = most_common_color
                        print(f"颜色识别稳定: {final_color} (置信度: {confidence:.2f})")
                
                # 达到稳定阈值后发送数据
                if (stable_count >= STABLE_THRESHOLD and 
                    final_color is not None):
                    formatted_data = f"{current_center[0]:04}{current_center[1]:04}{final_color}"
                    send_data(formatted_data)
                    print(f"稳定坐标发送: {formatted_data}")
                    return
        else:
            # 检查是否超时（200ms内没有检测到）
            if last_detection_time is not None:
                elapsed_time = (current_time - last_detection_time) / cv2.getTickFrequency() * 1000  # 毫秒
                if elapsed_time > timeout_ms:
                    print("检测超时，跳过本次识别")
                    continue  # 跳过本次识别但不重置stable_count
            
        # 总超时检测（8秒）
        if time.time() - start_time > 8.0:
            send_data("000000004")
            print("检测超时，发送默认信号")
            break
            
        time.sleep(0.05)



def station_view(frame, fine=False, target=(340.0, 140.0), calibration=None):
    """Correct native capture pixels before cropping or ring refinement."""
    if calibration is None:
        calibration=load_height_vision_config()
    try:
        if fine and frame.shape[:2] == (2464, 3264):
            roi = fine_station_roi(frame.shape, target)
            return station_undistort(frame, calibration['camera_matrix'], calibration['distortion'], roi=roi)
        frame=station_undistort(frame,calibration['camera_matrix'],calibration['distortion'])
    except (KeyError, ValueError, TypeError, cv2.error) as exc:
        raise RecognitionError('STATION TARGET' if fine and frame.shape[:2] == (2464, 3264) else 'STATION CALIBRATION') from exc
    if frame.shape[:2] == (2464, 3264):
        if fine:
            try:
                return fine_station_crop(frame, target)
            except ValueError:
                raise RecognitionError('STATION TARGET')
        return frame  # Coarse Hough is small; edge fitting uses these native pixels.
    elif frame.shape[:2] != (1080, 1920):
        raise RecognitionError('STATION SIZE')
    return frame if fine else working_frame(frame,(640,480))


_station_failure_writer = None
_station_trace_writer = None

def run_station_center(precision="coarse", archive=False):
    """
    检测粗加工区/暂存区三组同心圆的中间位。
    不做数字OCR：目标位1/2/3由STM32的机械位姿表决定。
    """
    global cap, cap2
    fine = precision == "fine"
    try:
        target = load_station_target()
        calibration = load_height_vision_config()
    except (RecognitionError, OSError, ValueError, KeyError, TypeError) as exc:
        print('STATION target error:', exc)
        send_data('STATION TARGET', MSG_ERROR)
        return False
    width, height = (1920, 1080) if fine else (640, 480)
    material_source=os.getenv('SWUST_COLOR_CAMERA_MATERIAL','/dev/video0')
    ring_source=os.getenv('SWUST_COLOR_CAMERA_RING','/dev/video0')
    try:
        if material_source==ring_source:
            if cap2 is not None and cap2 is not cap and cap2.isOpened():
                cap2.release()
            prepare_raw_camera()
            cap2=cap
        else:
            if cap is not None and cap.isOpened():
                cap.release()
            if cap2 is None or not cap2.isOpened():
                cap2 = open_camera("/dev/video0", cv2.CAP_V4L2, group="ring", size=(width, height))
    except (RecognitionError, OSError, ValueError, cv2.error):
        send_data("camera_error", MSG_ERROR)
        return False
    if not cap2.isOpened():
        send_data("camera_error", MSG_ERROR)
        return False
    stable_required = 2
    center_samples = []
    line_samples = []
    sample_kind = None
    search_samples = []
    started = time.time()
    last_frame = None
    frames_read = 0
    frames_detected = 0
    capture_seconds=view_seconds=detect_seconds=0.0
    blank_frames = 0
    no_ground_rings = False
    coarse_previous = None
    trace = None
    if archive:
        global _station_trace_writer
        if _station_trace_writer is None:
            _station_trace_writer = StationTraceWriter(os.getenv('SWUST_STACK_TRACE_ARCHIVE',
                str(Path(__file__).resolve().parent / 'stack_alignment_captures')))
        trace = StationTrace(_station_trace_writer, precision, target)

    while time.time() - started < 8.0:
        tick=time.monotonic()
        ok, frame = cap2.read()
        capture_seconds+=time.monotonic()-tick
        if not ok:
            time.sleep(0.03)
            continue
        raw_frame = frame
        tick=time.monotonic()
        try:
            full_view=station_view(frame,False,target,calibration) if fine else None
            # Correct the full capture once; the fine ROI is a view of those
            # same native pixels, avoiding a second lens remap.
            frame=(fine_station_crop(full_view,target) if fine and full_view.shape[:2]==(2464,3264)
                   else station_view(frame,fine,target,calibration))
        except RecognitionError as exc:
            print('STATION view error:', exc)
            send_data(str(exc), MSG_ERROR)
            return False
        view_seconds+=time.monotonic()-tick
        last_frame = frame
        frames_read += 1
        diagnostics={}
        tick=time.monotonic()
        if fine:
            result=station_joint_center(full_view,frame,target,
                        previous=(center_samples[-1] if center_samples else None),
                        line_previous=coarse_previous,diagnostics=diagnostics)
        else:
            result=find_station_center(frame,fine=False,target=target,
                                       previous=coarse_previous,diagnostics=diagnostics)
        detect_seconds+=time.monotonic()-tick
        if trace is not None:
            trace.observe(raw_frame, full_view if fine else frame, frame, result, diagnostics)
        blank_frames = blank_frames+1 if diagnostics.get('ground_rings')==0 else 0
        if not fine and blank_frames>=3:
            no_ground_rings=True
            break
        if result is None:
            coarse_previous = None
            center_samples = []
            line_samples = []
            continue
        coarse_previous = result.get('line_circles') if fine else result.get('circles')
        frames_detected += 1
        kind = result.get('kind', 'center')
        identity=(kind,result.get('search_axis','x'))
        if identity != sample_kind:
            center_samples, line_samples, search_samples = [], [], []
        sample_kind = identity
        center = (float(result['u']), float(result['v']))

        # Several concentric edges can move the Hough centre by a few pixels.
        # Confirm the same physical ring across frames and use its median.
        # XY confirmation remains; visual line angle does not gate IMU alignment.
        if center_samples and (
                np.linalg.norm(np.array(center) - np.array(center_samples[-1])) > (12 if fine else 4)):
            center_samples = []
            line_samples = []
            search_samples = []
        center_samples.append(center)
        center_samples = center_samples[-stable_required:]
        line_samples.append(float(result['line_angle_deg']))
        line_samples = line_samples[-stable_required:]
        if kind == 'search':
            search_samples.append(float(result['search_mm']))
            search_samples = search_samples[-stable_required:]
        if len(center_samples) >= stable_required:
            # Preserve subpixel medians until the packet's origin shift is applied.
            center = tuple(float(value) for value in np.median(center_samples, axis=0))
            try:
                if kind == 'search':
                    packet = station_coarse_packet(dict(kind='search', search_axis=result.get('search_axis','x'),
                                                       search_mm=float(np.median(search_samples))))
                    print('STATION two-ring search packet=%s' % packet)
                    send_data(packet, MSG_POSITION)
                    if trace is not None: trace.finish('search', packet)
                    return True
                packet_center = tuple(int(round(value)) for value in center) if fine else coarse_packet_center(center, target)
                packet = (station_fine_packet(dict(u=center[0],v=center[1],
                                                 line_angle_deg=float(np.median(line_samples)))) if fine else
                          station_coarse_packet({'u': center[0], 'v': center[1],
                                                 'line_angle_deg': float(np.median(line_samples))}, target))
            except ValueError:
                send_data('STATION RANGE', MSG_ERROR)
                return False
            print('STATION %s middle ring U=%.2f V=%.2f target=%.1f,%.1f packet=%s' %
                  (precision, center[0], center[1], target[0], target[1], packet))
            print('STATION_TIMING precision=%s total_ms=%.0f frames=%d detected=%d capture_ms=%.0f correction_ms=%.0f detect_ms=%.0f' %
                  (precision,(time.time()-started)*1000,frames_read,frames_detected,
                   capture_seconds*1000,view_seconds*1000,detect_seconds*1000),flush=True)
            send_data(packet, MSG_POSITION)
            if trace is not None: trace.finish('accepted', packet)
            return True

    print('STATION %s middle ring unavailable' % precision)
    send_data("000000004N" if no_ground_rings else "000000004", MSG_POSITION)
    if trace is not None: trace.finish('unavailable')
    # Archive independently: replying first alone still blocked the next request.
    global _station_failure_writer
    if _station_failure_writer is None:
        _station_failure_writer = StationFailureWriter(save_station_failure)
    _station_failure_writer.submit(last_frame, dict(
        precision=precision, target=list(target), frames_read=frames_read,
        frames_detected=frames_detected, stable_frames=len(center_samples),
        reason='no_ground_ring' if no_ground_rings else ('unstable' if frames_detected else 'no_valid_ring'),
        captured_at=time.time()), os.getenv('SWUST_STATION_FAILURE_ARCHIVE',
            str(Path(__file__).resolve().parent / 'station_failure_captures')))
    return False




def run_recognition(command, task_only=False):
    """Bounded recognition request; never commands arm/chassis motion."""
    global A, cap, cap2
    replied = [False]
    started = time.monotonic()

    def reply_task(found, evidence):
        global A
        A = list(found['value'])
        ser.write(make_frame('Q', found['value']))
        replied[0] = True
        print('QR_REPLY value=%s elapsed=%.3fs size=%s' %
              (found['value'], time.monotonic()-started, getattr(evidence, 'shape', None)), flush=True)
    for camera in (cap, cap2):
        if camera is not None and camera.isOpened():
            camera.release()
    try:
        roi_text = os.getenv("SWUST_RECOGNITION_ROI", "")
        roi = tuple(int(v) for v in roi_text.split(",")) if roi_text else None
        if roi is not None and len(roi) != 4:
            raise RecognitionError("ROI ERROR")
        camera = os.getenv("SWUST_RECOGNITION_CAMERA", "/dev/video1")
        capture = globals().get('task_cap') if task_only else None
        found, frame = scan_camera(
            command, int(camera) if camera.isdigit() else camera, roi,
            model_config=os.getenv("SWUST_3D_MODEL_CONFIG"),
            language=os.getenv("SWUST_OCR_LANGUAGE", "eng+chi_sim"), task_only=task_only,
            on_result=reply_task if task_only else None, capture=capture)
        if task_only:
            if not replied[0]:
                reply_task(found, frame)
            # Evidence storage must not delay motion or invalidate a sent task.
            try:
                archive_result(found, frame, os.getenv("SWUST_RECOGNITION_ARCHIVE",
                               str(Path(__file__).resolve().parent / "recognition_runs")))
            except (RecognitionError, OSError, ValueError, cv2.error) as exc:
                print("Task archive error:", exc)
            return True
        archive_result(found, frame, os.getenv("SWUST_RECOGNITION_ARCHIVE",
                       str(Path(__file__).resolve().parent / "recognition_runs")))
        ser.write(make_frame('Q' if task_only else command, found['value']))
        return True
    except (RecognitionError, OSError, ValueError, KeyError, cv2.error) as exc:
        print("Recognition error:", exc)
        if replied[0]:
            return True  # Camera teardown cannot retract an already-sent task.
        message = str(exc) if isinstance(exc, RecognitionError) else "RECOG ERROR"
        ser.write(make_frame('E', message))
        return False
    finally:
        warm_capture = globals().get('task_cap')
        if task_only and warm_capture is not None:
            warm_capture.release()
            globals()['task_cap'] = None




def run_erweima():
    return run_recognition('K', task_only=True)


def prepare_task_camera():
    """Open and warm the USB QR camera before the vehicle reaches the board."""
    global task_cap
    if task_cap is None or not task_cap.isOpened():
        camera = os.getenv("SWUST_RECOGNITION_CAMERA", "/dev/video1")
        try:
            configure_qr_exposure(int(camera) if camera.isdigit() else camera)
        except (OSError, ValueError) as exc:
            raise RecognitionError('QR EXPOSURE') from exc
        print('QR_EXPOSURE device=%s shutter=1/250 exposure_us=4000' % camera,
              flush=True)
        task_cap = open_camera(int(camera) if camera.isdigit() else camera, group=None)
        if not task_cap.isOpened():
            task_cap.release()
            task_cap = None
            raise RecognitionError('CAMERA ERROR')
        for _ in range(4):
            ok, frame = task_cap.read()
            if not ok or frame is None:
                task_cap.release()
                task_cap = None
                raise RecognitionError('FRAME ERROR')
    return task_cap


def task_scan_frame(frame):
    """Keep up to 48 decode-sized frames (~75 MB), rather than 48 full-HD frames."""
    height, width = frame.shape[:2]
    scale = min(1.0, 960.0 / width, 540.0 / height)
    if scale < 1.0:
        return cv2.resize(frame, (round(width*scale), round(height*scale)),
                          interpolation=cv2.INTER_AREA)
    return frame


class MovingTaskScanner:
    """Accept the first valid task frame while the car is moving."""
    def __init__(self):
        self.lock = threading.Lock()
        self.ready = threading.Condition()
        self.frames = deque(maxlen=48)
        self.captured = self.decoded = self.dropped = 0
        self.capture_thread = None
        self.decode_thread = None
        self.capture_done = False
        self.stop = threading.Event()
        self.value = None
        self.error = None

    def running(self):
        return ((self.capture_thread is not None and self.capture_thread.is_alive()) or
                (self.decode_thread is not None and self.decode_thread.is_alive()))

    def snapshot(self):
        with self.lock:
            return self.value, self.error

    def start(self, capture=None):
        if self.running():
            return False
        with self.lock:
            self.value = None
            self.error = None
        with self.ready:
            self.frames.clear()
            self.captured = self.decoded = self.dropped = 0
            self.capture_done = False
        self.stop.clear()
        self.decode_thread = threading.Thread(target=self._decode, daemon=True)
        self.capture_thread = threading.Thread(target=self._capture,
                                               args=(capture,), daemon=True)
        self.decode_thread.start()
        self.capture_thread.start()
        return True

    def _capture(self, capture):
        recorder = QRFrameRecorder()
        try:
            roi_text = os.getenv('SWUST_RECOGNITION_ROI', '')
            roi = tuple(int(v) for v in roi_text.split(',')) if roi_text else None
            if roi is not None and len(roi) != 4:
                raise RecognitionError('ROI ERROR')
            if capture is None:
                camera = os.getenv('SWUST_RECOGNITION_CAMERA', '/dev/video1')
                try:
                    configure_qr_exposure(int(camera) if camera.isdigit() else camera)
                except (OSError, ValueError) as exc:
                    raise RecognitionError('QR EXPOSURE') from exc
                capture = open_camera(int(camera) if camera.isdigit() else camera, group=None)
            if not capture.isOpened():
                raise RecognitionError('CAMERA ERROR')
            while not self.stop.is_set():
                ok, frame = capture.read()
                if not ok or frame is None:
                    if self.stop.is_set():
                        break
                    raise RecognitionError('FRAME ERROR')
                raw_frame = frame
                frame = task_scan_frame(crop_roi(frame, roi))
                recorder.submit(raw_frame, frame)
                # Continue decoding the captured window after the board leaves
                # view. Only the first valid task is needed, not 48 agreements.
                with self.ready:
                    self.captured += 1
                    if len(self.frames) == self.frames.maxlen:
                        self.dropped += 1
                    self.frames.append(frame)
                    self.ready.notify()
        except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
            with self.lock:
                self.error = str(exc) if isinstance(exc, RecognitionError) else 'QR CAMERA'
            print('QR capture error:', exc, flush=True)
        finally:
            recorder.close()
            if capture is not None:
                capture.release()
            with self.ready:
                self.capture_done = True
                self.ready.notify_all()

    def _decode(self):
        try:
            last_report = time.monotonic()
            while True:
                with self.ready:
                    while not self.frames and not self.capture_done and not self.stop.is_set():
                        self.ready.wait(0.1)
                    if not self.frames:
                        return
                    frame = self.frames.popleft()
                # _capture has already cropped and resized the stored frame.
                found = read_moving_task_qr(frame)
                with self.ready:
                    self.decoded += 1
                    counts = (self.captured, self.decoded, len(self.frames), self.dropped)
                if time.monotonic()-last_report >= 2.0:
                    print('QR_SCAN captured=%d decoded=%d queued=%d dropped=%d' % counts,
                          flush=True)
                    last_report = time.monotonic()
                if found is None or not task_valid(found['value']):
                    continue
                with self.lock:
                    self.value = found['value']
                self.stop.set()
                print('QR_PREFETCH value=%s' % found['value'], flush=True)
                try:
                    archive_result(found, frame, os.getenv(
                        'SWUST_RECOGNITION_ARCHIVE',
                        str(Path(__file__).resolve().parent / 'recognition_runs')))
                except (RecognitionError, OSError, ValueError, cv2.error) as exc:
                    print('QR evidence error:', exc, flush=True)
                return
        except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
            with self.lock:
                self.error = str(exc) if isinstance(exc, RecognitionError) else 'QR CAMERA'
            self.stop.set()
            print('QR decode error:', exc, flush=True)
        finally:
            self.stop.set()




def capture_calibration_points(group):
    """Sample the central color patch; screen displays results rather than video."""
    global cap, cap2
    for previous in (cap, cap2):
        if previous is not None and previous.isOpened():
            previous.release()
    source = os.getenv('SWUST_COLOR_CAMERA_'+group.upper(), '/dev/video0')
    capture = open_camera(int(source) if source.isdigit() else source, group=group, draft=True)
    if not capture.isOpened():
        capture.release()
        raise RecognitionError('CAMERA ERROR')
    points = []
    try:
        for _ in range(5):
            ok, frame = capture.read()
            if not ok:
                raise RecognitionError('FRAME ERROR')
        controls = COLOR_CALIBRATION.draft['groups'][group]['controls']
        if not controls:
            exposure = capture.get(cv2.CAP_PROP_EXPOSURE)
            balance = capture.get(cv2.CAP_PROP_WB_TEMPERATURE)
            auto_exposure = capture.get(cv2.CAP_PROP_AUTO_EXPOSURE)
            auto_balance = capture.get(cv2.CAP_PROP_AUTO_WB)
            if np.isfinite(exposure) and exposure != 0:
                if capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25):
                    if capture.set(cv2.CAP_PROP_EXPOSURE, exposure):
                        controls['exposure'] = exposure
                    else:
                        capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, auto_exposure)
            if np.isfinite(balance) and balance > 0:
                if capture.set(cv2.CAP_PROP_AUTO_WB, 0):
                    if capture.set(cv2.CAP_PROP_WB_TEMPERATURE, balance):
                        controls['white_balance'] = balance
                    else:
                        capture.set(cv2.CAP_PROP_AUTO_WB, auto_balance)
        deadline = time.monotonic()+5
        while len(points) < 12 and time.monotonic() < deadline:
            ok, frame = capture.read()
            if not ok:
                raise RecognitionError('FRAME ERROR')
            roi_text = os.getenv('SWUST_COLOR_ROI_'+group.upper(), '')
            if roi_text:
                roi = tuple(int(v) for v in roi_text.split(','))
                if len(roi) != 4:
                    raise RecognitionError('ROI ERROR')
            else:
                height, width = frame.shape[:2]
                w, h = max(10, width//5), max(10, height//5)
                roi = ((width-w)//2, (height-h)//2, w, h)
            patch = cv2.cvtColor(crop_roi(frame, roi), cv2.COLOR_BGR2HSV).reshape(-1, 3)
            points.append(patch[::max(1, len(patch)//200)].copy())
        if len(points) < 12:
            raise RecognitionError('CAL QUALITY')
        return np.concatenate(points)
    finally:
        capture.release()



def calibration_reply(sequence, event, group, code, quality=0, coverage=0, recognized='0'):
    # M payload: seqHEX4 event group color qualityDEC3 coverageDEC3 result/error.
    return make_frame('M', '{:04X}{}{}{}{:03d}{:03d}{}'.format(
        sequence, event, group, code, quality, coverage, recognized))



def handle_color_calibration(data):
    match = re.fullmatch(r'~([0-9A-Fa-f]{4})([1-9])([12])([0-6])', data)
    if match is None:
        return None
    sequence = int(match.group(1), 16)
    action, group_id, code = match.group(2, 3, 4)
    group = 'material' if group_id == '1' else 'ring'
    quality, coverage, recognized = 0, 0, '0'
    try:
        if action == '1':
            COLOR_CALIBRATION.begin()
            event = 'L' if COLOR_CALIBRATION.load_error else 'A'
        elif action == '5':
            COLOR_CALIBRATION.cancel()
            event = 'X'
        else:
            COLOR_CALIBRATION.require_active()
            if action == '4':
                COLOR_CALIBRATION.save()
                event = 'W'
            elif action == '6':
                COLOR_CALIBRATION.reset(group)
                event = 'D'
            elif code not in '123456':
                raise RecognitionError('CAL NO SAMPLE')
            elif action == '2':
                quality, coverage = COLOR_CALIBRATION.sample(group, code, capture_calibration_points(group))
                event = 'P'
            elif action == '3':
                quality, coverage, recognized = COLOR_CALIBRATION.preview(group, code, capture_calibration_points(group))
                event = 'T'
            else:
                quality, coverage = COLOR_CALIBRATION.tune(group, code, int(action)-7)
                event = action
        return calibration_reply(sequence, event, group_id, code, quality, coverage, recognized)
    except (RecognitionError, OSError, ValueError, KeyError, cv2.error) as exc:
        errors = {'CAMERA ERROR': '1', 'FRAME ERROR': '1', 'CONTROL ERROR': '1',
                  'CAL QUALITY': '2', 'CAL NOT ACTIVE': '3', 'CAL NO SAMPLE': '4',
                  'CAL VERIFY': '4', 'CAL CONFLICT': '6', 'CAL BUSY': '8', 'ROI ERROR': '9'}
        error = '5' if isinstance(exc, OSError) else errors.get(str(exc), '9')
        print('Color calibration error:', exc)
        return calibration_reply(sequence, 'E', group_id, code, recognized=error)



class SerialInterruptHandler:
    def __init__(self):
        self.running = True
        self.paused = False
        self.last_data_time = time.time()
        self.last_calibration_request = None
        self.last_calibration_reply = None
        self.last_restart_sequence = None
        self.task_scanner = MovingTaskScanner()
        self.task_requested = False
        self.task_scan_retries = 0

    def start_task_scan(self):
        global task_cap
        if self.task_scanner.running():
            return
        capture, task_cap = task_cap, None
        self.task_scanner.start(capture)

    def deliver_task_if_ready(self):
        global A
        if not self.task_requested:
            return
        value, error = self.task_scanner.snapshot()
        if value is not None:
            A = list(value)
            send_data(value, MSG_TASK)
            self.task_requested = False
        elif error is not None and not self.task_scanner.running():
            if self.task_scan_retries < 1:
                self.task_scan_retries += 1
                self.start_task_scan()
            else:
                send_data(error, MSG_ERROR)
                self.task_requested = False
    def handle_serial_data(self, data):
        if data.strip() == 'p':
            # STM32 sends this during its final turn. Warm the shared camera,
            # but do not measure a position until the chassis has stopped.
            self.last_data_time = time.time()
            try:
                if not COLOR_CALIBRATION.active:
                    prepare_raw_camera(reopen=False)
            except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
                print('CAM warmup:', str(exc), flush=True)
            return
        raw = data.strip().startswith('&') or data.strip() in ('2', 'a', '3', '4', '5', '6', 'b', 'c', 'j', 'k', 'l', 'm', 'n', 'o')
        if not raw:
            return self._handle_serial_data(data)
        try:
            if COLOR_CALIBRATION.active:
                send_data('CAL ACTIVE', MSG_ERROR)
                return
            prepare_raw_camera(reopen=False)
            print('RAW waiting:', data.strip(), flush=True)
            return self._handle_serial_data(data)
        except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
            print('RAW error:', data.strip(), str(exc), flush=True)
            message = str(exc) if isinstance(exc, RecognitionError) else 'RAW ERROR'
            send_data(message, MSG_ERROR)
            if cap is not None:
                cap.release()

    def _handle_serial_data(self, data):
        """处理接收到的串口数据"""
        global cap, cap2, C_1, C_2, C_1_loop2, C_2_loop2
        global INDEX, INDEX1, INDEX2, INDEX_loop2, INDEX1_loop2, INDEX2_loop2
        data = data.strip()
        print(f"接收到: {data}")
        self.last_data_time = time.time()
        if data.startswith('~VRST:'):
            sequence=vision_restart_sequence(data)
            if sequence is None:
                print('忽略无效的视觉重启指令', flush=True)
                return
            if sequence==self.last_restart_sequence:
                return
            self.last_restart_sequence=sequence
            self.task_scanner.stop.set()
            for worker in (self.task_scanner.capture_thread, self.task_scanner.decode_thread):
                if worker is not None:
                    worker.join(timeout=2)
            ser.close()
            restart_program()
        elif data.startswith('~'):
            if data == self.last_calibration_request:
                reply = self.last_calibration_reply
            else:
                reply = handle_color_calibration(data)
                if reply is not None:
                    self.last_calibration_request = data
                    self.last_calibration_reply = reply
            if reply is not None:
                ser.write(reply)
        elif data == "!":
            reboot_jetson()
        elif data == "h":
            print("收到STM32视觉健康查询")
            send_data("ready", MSG_STATUS)
        elif data == "q":
            # Start capturing the approaching QR board before the QR waypoint.
            self.task_scan_retries = 0
            self.start_task_scan()
        elif data == "g":
            # STM32 sends this only after closed-loop raw alignment succeeds.
            for capture in (cap, cap2):
                if capture is not None and capture.isOpened():
                    capture.release()
            send_data("RAW PAUSED", MSG_STATUS)
            ser.flush()
            ser.close()
            self.paused = True
            print("RAW alignment complete; vision paused, UART/cameras released", flush=True)
        elif COLOR_CALIBRATION.active:
            send_data('CAL ACTIVE', MSG_ERROR)
        elif data in KINDS:
            run_recognition(data)
        elif data == "1":
            print('Task requested; use video frames already scanned', flush=True)
            value, error = self.task_scanner.snapshot()
            if value is None and not self.task_scanner.running():
                self.start_task_scan()
            self.task_requested = True
            self.deliver_task_if_ready()
        elif data.startswith('&'):
            from raw_color_first import pending_colours
            colours=pending_colours(data)
            print('RAW pending colours:', ','.join(colours), flush=True)
            run_height_grasp_target(colours[0],allowed_colors=colours)
        elif data in ('j','k','l','m','n','o'):
            index=ord(data)-ord('j')
            # Existing A stores triplets at 0..2 and 8..10 (9-byte task separator).
            task_index=index if index<3 else index+5
            run_height_grasp_target(A[task_index])
        elif data == "2":
            print(f"检测到任务2: 执行物块检测")
            C_1 = run_wukuaiyuanxin_1()
        elif data == "a":
            print(f"检测到任务2: 执行物块检测")
            C_1_loop2 = run_wukuaiyuanxin_1()
        elif data == "3":
            print(f"检测到任务2: 执行第一圈的转盘物块检测")
            LOOP1()
            if cap and cap.isOpened():
                cap.release()
        elif data == "4":
            print(f"检测到任务2: 执行第二圈的转盘物块检测")
            LOOP2()
            if cap and cap.isOpened():
                cap.release()
        elif data == "5":
            print(f"first loop已经抓完第一个物块，识别第二个物块是否稳定")
            if INDEX1 == 1:
                run_wukuaiyuanxin_xuanzequyu(INDEX1, A[1])
            else:
                run_wukuaiyuanxin_xuanzequyu(0, A[1])
        elif data == "6":
            print(f"first_loop已经抓完第二个物块，识别第三个物块是否稳定")
            if INDEX2 == 1:
                run_wukuaiyuanxin_xuanzequyu(INDEX2, A[2])
            else:
                run_wukuaiyuanxin_xuanzequyu(0, A[2])
        elif data == "b":
            print(f"second_loop已经抓完第一个物块，识别第二个物块是否稳定")
            if INDEX1_loop2 == 1:
                run_wukuaiyuanxin_xuanzequyu(INDEX1_loop2, A[9])
            else:
                run_wukuaiyuanxin_xuanzequyu(0, A[9])
        elif data == "c":
            print(f"second_loop已经抓完第二个物块，识别第三个物块是否稳定")
            if INDEX2_loop2 == 1:
                run_wukuaiyuanxin_xuanzequyu(INDEX2_loop2, A[10])
            else:
                run_wukuaiyuanxin_xuanzequyu(0, A[10])
        elif data == "7":
            run_station_center("coarse")
        elif data == "8":
            run_station_center("fine")
            if cap2 is not cap and cap2 and cap2.isOpened():
                cap2.release()
        elif data == "9":
            run_station_center("coarse", archive=True)
        elif data == "0":
            run_station_center("fine", archive=True)
            if cap2 is not cap and cap2 and cap2.isOpened():
                cap2.release()
        elif data == "d":
            print(f"进行色环检测的直线纠偏")
            #detect_boundary_line()
            send_data("000000000")
        elif data == "r":
            print('忽略单字节 r：重启需要完整校验指令', flush=True)
        elif data == "end":
            print(f"任务序列完成。")
            self.running = False
    def recover_serial(self):
        """Keep cameras/task state across USB disconnects; never resend ready."""
        global ser,_serial_pending
        port,baud=ser.port,ser.baudrate
        try:ser.close()
        except (OSError,serial.SerialException):pass
        while self.running:
            try:
                ser=serial.Serial(port=port,baudrate=baud,timeout=0.1)
                _serial_pending=''
                print('SERIAL reconnected; task state retained, no startup ready',flush=True)
                return True
            except (OSError,serial.SerialException) as exc:
                print('SERIAL waiting for reconnect:',exc,flush=True)
                time.sleep(1)
        return False

    def run(self):
        """主运行循环"""
        global task_cap
        if not ser.is_open:
            ser.open()
        if os.name == 'posix':
            try:
                prepare_task_camera()
                print("QR camera ready before departure", flush=True)
            except Exception as exc:
                print("QR camera prewarm failed; will retry at station:", exc, flush=True)
            try:
                prepare_raw_camera()
                print("Material camera ready before departure", flush=True)
            except Exception as exc:
                print("Material camera prewarm failed; will retry at station:", exc, flush=True)
        print(f"串口 {ser.port} 已打开")
        send_data("ready", MSG_STATUS)
        print("已发送ready")
        
        pending_command=None
        try:
            while self.running:
                if self.paused:
                    # Keep the service alive so Restart=always cannot reopen UART.
                    time.sleep(0.1)
                    continue
                try:
                    data=pending_command or receive_data()
                    if data:
                        pending_command=data
                        self.handle_serial_data(data)
                        pending_command=None
                    else:
                        time.sleep(0.01)
                    self.deliver_task_if_ready()
                except (OSError,serial.SerialException) as exc:
                    print('SERIAL I/O interrupted:',exc,flush=True)
                    if not self.recover_serial():break
                    # If a requested observation failed to send, restart that
                    # observation using fresh frames. Never resend saved coordinates.
                    continue
                    
                # 检查长时间未收到数据的情况
                if time.time() - self.last_data_time > 300:  # 60秒无数据
                    print("警告: 300秒未收到任何数据，检查连接...")
                    self.last_data_time = time.time()
                    
        except KeyboardInterrupt:
            print("程序被用户终止")
        finally:
            ser.close()
            print(f"串口 {ser.port} 已关闭")
            # 释放所有摄像头资源
            if cap and cap.isOpened():
                cap.release()
            if cap2 and cap2.isOpened():
                cap2.release()
            if task_cap and task_cap.isOpened():
                task_cap.release()
            pass  # Production runs without GUI.


if __name__ == "__main__":
    handler = SerialInterruptHandler()
    handler.run()
