import ast
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np
import qrcode
from barcode import Code128
from barcode.writer import ImageWriter
import recognition as r


class RecognitionTests(unittest.TestCase):
    def test_task_constraints(self):
        self.assertTrue(r.task_valid('156+123+516+231'))
        for value in ['111+123+111+231', '156+111+516+231', '156+123+123+231', 'abc']:
            self.assertFalse(r.task_valid(value))

    def test_qr_actual_decode(self):
        frame = cv2.cvtColor(np.array(qrcode.make('156+123+516+231').convert('RGB')), cv2.COLOR_RGB2BGR)
        self.assertEqual(r.read_codes(frame, 'qr')['value'], '156+123+516+231')
        self.assertIsNone(r.read_codes(frame, 'barcode'))

    def test_barcode_actual_decode(self):
        stream = io.BytesIO()
        Code128('SWUST2026', writer=ImageWriter()).write(stream)
        frame = cv2.imdecode(np.frombuffer(stream.getvalue(), np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(r.read_codes(frame, 'barcode')['value'], 'SWUST2026')
        self.assertIsNone(r.read_codes(frame, 'qr'))

    def test_shapes_actual_contours(self):
        for name in ['CIRCLE', 'SQUARE', 'RECTANGLE', 'TRIANGLE']:
            frame = np.full((300, 300, 3), 255, np.uint8)
            if name == 'CIRCLE':
                cv2.circle(frame, (150, 150), 80, (0, 0, 0), -1)
            elif name == 'TRIANGLE':
                cv2.fillPoly(frame, [np.array([[150, 40], [40, 240], [260, 240]])], (0, 0, 0))
            else:
                cv2.rectangle(frame, (50, 70), (250, 270 if name == 'SQUARE' else 200), (0, 0, 0), -1)
            self.assertEqual(r.read_shape(frame)['value'], name)
        self.assertIsNone(r.read_shape(np.full((300, 300, 3), 255, np.uint8)))

    def test_six_colors_and_unknown(self):
        for code, hsv in {'1': (0, 200, 200), '2': (25, 200, 200), '3': (120, 200, 200),
                          '4': (60, 200, 200), '5': (0, 0, 20), '6': (95, 150, 200)}.items():
            frame = cv2.cvtColor(np.full((50, 50, 3), hsv, np.uint8), cv2.COLOR_HSV2BGR)
            self.assertEqual(r.read_color(frame)['value'], code)
        self.assertIsNone(r.read_color(np.full((50, 50, 3), 255, np.uint8)))

    def test_ocr_confidence_and_digit_validation(self):
        frame = np.zeros((30, 80, 3), np.uint8)
        with patch('pytesseract.image_to_data', return_value={'text': ['', '123'], 'conf': [-1, 95]}):
            self.assertEqual(r.read_text(frame, 'digits')['value'], '123')
        with patch('pytesseract.image_to_data', return_value={'text': ['ABC'], 'conf': [95]}):
            self.assertIsNone(r.read_text(frame, 'digits'))
        with patch('pytesseract.image_to_data', return_value={'text': ['文字'], 'conf': [95]}):
            self.assertEqual(r.read_text(frame, 'text')['value'], '文字')
        with patch('pytesseract.image_to_data', return_value={'text': ['123'], 'conf': [20]}):
            self.assertIsNone(r.read_text(frame, 'digits'))

    def test_stability_gap_and_change(self):
        s = r.StableResult()
        for value in ['A', 'A', None, 'B', 'B']:
            self.assertIsNone(s.update(value))
        self.assertEqual(s.update('B'), 'B')

    def test_wire_and_archive(self):
        frame = r.make_frame('T', '文字')
        self.assertEqual(len(frame), 19)
        self.assertEqual(frame[2:17].rstrip(b'\0').decode('utf-8'), '文字')
        checksum = 0
        for value in frame[1:17]:
            checksum ^= value
        self.assertEqual(checksum, frame[17])
        with self.assertRaises(r.RecognitionError):
            r.make_frame('T', 'X'*16)
        with tempfile.TemporaryDirectory() as folder:
            r.archive_result(r.result('text', 'X'*100), np.zeros((20, 20, 3), np.uint8), folder)
            saved = next(Path(folder).glob('*.json'))
            record = json.loads(saved.read_text(encoding='utf-8'))
            self.assertEqual(record['value'], 'X'*100)
            self.assertTrue((Path(folder)/record['image']).is_file())

    def test_3d_missing_and_no_silhouette_fallback(self):
        with self.assertRaisesRegex(r.RecognitionError, '3D MODEL NEEDED'):
            r.Recognizer().recognize(np.zeros((50, 50, 3), np.uint8), 'object3d')

    def test_3d_model_contract(self):
        class Net:
            def setInput(self, tensor):
                self.tensor = tensor
            def forward(self):
                return np.array([[9, 0, -1]], np.float32)
        net = Net()
        with tempfile.TemporaryDirectory() as folder:
            config = Path(folder)/'config.json'
            config.write_text(json.dumps({'model': 'test.onnx', 'labels': ['CUBE', 'SPHERE', 'UNKNOWN'],
                'size': [16, 16], 'rgb': True, 'scale': 1/255, 'mean': [0, 0, 0],
                'std': [1, 1, 1], 'output': 'logits', 'threshold': 0.85, 'margin': 0.2}))
            with patch('cv2.dnn.readNetFromONNX', return_value=net):
                found = r.ObjectModel(config).recognize(np.full((30, 30, 3), (0, 0, 255), np.uint8))
            self.assertEqual(found['value'], 'CUBE')
            self.assertEqual(net.tensor.shape, (1, 3, 16, 16))
            self.assertAlmostEqual(float(net.tensor[0, 0, 0, 0]), 1)

    def test_camera_timeout_releases(self):
        class Capture:
            released = False
            def isOpened(self): return True
            def set(self, *args): return True
            def release(self): self.released = True
        cap = Capture()
        with patch('cv2.VideoCapture', return_value=cap):
            with self.assertRaisesRegex(r.RecognitionError, 'NO STABLE RESULT'):
                r.scan_camera('K', timeout=0)
        self.assertTrue(cap.released)

    def test_integration_parses_without_opening_hardware(self):
        tree = ast.parse((Path(__file__).parent/'SWUST2026.py').read_text(encoding='utf-8'))
        classes = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'VisionService']
        self.assertEqual(len(classes), 1)
        self.assertIn('recognize', [n.name for n in classes[0].body if isinstance(n, ast.FunctionDef)])


if __name__ == '__main__':
    unittest.main(verbosity=2)
