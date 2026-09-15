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
        for obj in decode(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)):
            if (obj.type == 'QRCODE') == (kind == 'qr'):
                try:
                    values.add(obj.data.decode('utf-8').strip())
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
    for code, bands in COLORS.items():
        mask = np.zeros(frame.shape[:2], np.uint8)
        for lower, upper in bands:
            mask |= cv2.inRange(hsv, np.array(lower), np.array(upper))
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


def scan_camera(command, camera='/dev/video_xia0', roi=None, timeout=12,
                model_config=None, language='eng+chi_sim', task_only=False, on_frame=None):
    kind = 'qr' if task_only else KINDS[command]
    capture = cv2.VideoCapture(camera)
    if not capture.isOpened():
        capture.release()
        raise RecognitionError('CAMERA ERROR')
    recognizer = Recognizer(model_config, language)
    stable = StableResult(3)
    deadline = time.monotonic()+timeout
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
    parser.add_argument('--camera', default='/dev/video_xia0')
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
