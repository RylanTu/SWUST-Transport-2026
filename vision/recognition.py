"""Offline/live recognizers. Importing this module never opens serial or a camera."""
import argparse
import json
import os
import re
import time
from pathlib import Path

import cv2
import numpy as np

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
        return json.loads(json.dumps({'version': 1, 'groups': {
            group: {'ranges': COLORS, 'controls': {}} for group in ('material', 'ring')}}))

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
            valid = points[:, 2] <= 100
        else:
            valid = (points[:, 1] >= 35) & (points[:, 2] >= 35) & (points[:, 2] <= 250)
        coverage = float(np.mean(valid))
        if coverage < 0.65:
            raise RecognitionError('CAL QUALITY')
        colored = points[valid]
        lo = np.percentile(colored, 5, axis=0)
        hi = np.percentile(colored, 95, axis=0)
        if code == '5':
            if np.median(colored[:, 2]) > 75:
                raise RecognitionError('CAL QUALITY')
            bands = [[[0, 0, 0], [180, 255, min(100, int(hi[2])+self.margins[2])]]]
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


def open_camera(camera, backend=None, group='material', draft=False, size=(640, 480)):
    if group is not None:
        camera = os.getenv('SWUST_COLOR_CAMERA_'+group.upper(), str(camera))
        camera = int(camera) if str(camera).isdigit() else camera
    # IMX219 exposes raw Bayer over V4L2; Argus ISP must convert it to BGR.
    if isinstance(camera, str) and camera.startswith('csi:'):
        sensor = int(camera.split(':', 1)[1])
        width, height = size
        flip = int(os.getenv('SWUST_CSI_FLIP', '0'))
        if sensor < 0 or min(width, height) <= 0 or flip not in range(8):
            raise RecognitionError('CSI CONFIG ERROR')
        camera = (
            'nvarguscamerasrc sensor-id=%d ! '
            'video/x-raw(memory:NVMM), format=(string)NV12, framerate=(fraction)30/1 ! '
            'nvvidconv flip-method=%d ! '
            'video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! '
            'videoconvert ! video/x-raw, format=(string)BGR ! '
            'appsink max-buffers=1 drop=true sync=false'
        ) % (sensor, flip, width, height)
        backend = cv2.CAP_GSTREAMER
    capture = cv2.VideoCapture(camera) if backend is None else cv2.VideoCapture(camera, backend)
    try:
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


def read_codes(frame, kind):
    values = set()
    if kind == 'qr':
        detector = cv2.QRCodeDetector()
        value, _, _ = detector.detectAndDecode(frame)
        if value:
            values.add(value.strip())
        if hasattr(detector, 'detectAndDecodeMulti'):
            ok, decoded, _, _ = detector.detectAndDecodeMulti(frame)
            if ok:
                values.update(v.strip() for v in decoded if v.strip())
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
    except (ImportError, OSError):
        if kind == 'barcode':
            raise RecognitionError('ZBAR MISSING')
    # Multiple different codes need a tighter ROI, not an arbitrary first result.
    return result(kind, next(iter(values))) if len(values) == 1 else None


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
        gray = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
        data = pytesseract.image_to_data(gray, lang='eng' if kind == 'digits' else language,
                                       config=config, output_type=pytesseract.Output.DICT, timeout=3)
    except (ImportError, OSError, RuntimeError) as exc:
        raise RecognitionError('OCR UNAVAILABLE') from exc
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
            return read_codes(frame, kind)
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
                model_config=None, language='eng+chi_sim', task_only=False, on_frame=None):
    kind = 'qr' if task_only else KINDS[command]
    capture = open_camera(camera, group='material' if kind == 'color' else None)
    if not capture.isOpened():
        capture.release()
        raise RecognitionError('CAMERA ERROR')
    recognizer = Recognizer(model_config, language)
    # A valid competition task QR can be acted on immediately.
    stable = StableResult(1 if task_only else 3)
    deadline = time.monotonic()+timeout if timeout is not None else float('inf')
    try:
        while time.monotonic() < deadline:
            ok, frame = capture.read()
            if not ok:
                raise RecognitionError('FRAME ERROR')
            if on_frame is not None:
                on_frame(frame)
            found = recognizer.recognize(crop_roi(frame, roi), kind)
            if task_only and found and not task_valid(found['value']):
                found = None
            if stable.update(found['value'] if found else None):
                return found, frame
        raise RecognitionError('NO STABLE RESULT')
    finally:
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=KINDS.values(), required=True)
    parser.add_argument('--image', type=Path)
    parser.add_argument('--camera', default='/dev/video1')
    parser.add_argument('--roi', type=int, nargs=4)
    parser.add_argument('--model-config', default=os.getenv('SWUST_3D_MODEL_CONFIG'))
    parser.add_argument('--language', default='eng+chi_sim')
    parser.add_argument('--archive', default='recognition_runs')
    args = parser.parse_args()
    try:
        if args.image:
            frame = cv2.imdecode(np.frombuffer(args.image.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
            found = Recognizer(args.model_config, args.language).recognize(crop_roi(frame, args.roi), args.mode)
            if found is None:
                raise RecognitionError('NO RESULT')
        else:
            command = next(k for k, v in KINDS.items() if v == args.mode)
            camera = int(args.camera) if args.camera.isdigit() else args.camera
            found, frame = scan_camera(command, camera, args.roi, model_config=args.model_config, language=args.language)
        print(json.dumps(archive_result(found, frame, args.archive), ensure_ascii=False, indent=2))
    except (RecognitionError, OSError, ValueError, cv2.error) as exc:
        parser.exit(1, str(exc)+'\n')


if __name__ == '__main__':
    main()
