import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import recognition
from visual_debug import TestState


class OcrProcessingTests(unittest.TestCase):
    def test_task_retries_invalid_then_accepts_one_valid_barcode(self):
        from unittest.mock import Mock
        from visual_debug import inspect_frame
        image = np.zeros((40, 80, 3), np.uint8)
        recognizer = Mock()
        recognizer.recognize.side_effect = [dict(value='invalid'), None,
                                           None, dict(value='156+123+516+231')]
        state = TestState()
        state.start('task', 0)
        state.accept(inspect_frame(image, None, 'task', recognizer, '1'))
        self.assertTrue(state.active)
        state.accept(inspect_frame(image, None, 'task', recognizer, '1'))
        self.assertFalse(state.active)
        self.assertTrue(state.status.startswith('PASS'))

    def test_large_input_is_bounded_and_digits_use_english(self):
        def data(image, **kwargs):
            self.assertLessEqual(image.shape[1], 1304)
            self.assertLessEqual(image.shape[0], 504)
            self.assertEqual(kwargs['lang'], 'eng')
            return dict(text=['123'], conf=['90'])
        stub = SimpleNamespace(image_to_data=data, Output=SimpleNamespace(DICT='dict'))
        with patch.dict(sys.modules, pytesseract=stub):
            result = recognition.read_text(np.full((1080, 1920, 3), 255, np.uint8), 'digits')
        self.assertEqual(result['value'], '123')

    def test_timeout_retries_but_low_confidence_is_rejected(self):
        def timeout(*args, **kwargs):
            raise RuntimeError('Tesseract process timeout')
        stub = SimpleNamespace(image_to_data=timeout, Output=SimpleNamespace(DICT='dict'))
        with patch.dict(sys.modules, pytesseract=stub):
            self.assertIsNone(recognition.read_text(np.zeros((40, 80, 3), np.uint8), 'digits'))
            stub.image_to_data = lambda *a, **k: dict(text=['123'], conf=['40'])
            self.assertIsNone(recognition.read_text(np.zeros((40, 80, 3), np.uint8), 'digits'))

    def test_ocr_requires_two_matching_samples(self):
        state = TestState()
        state.start('digits', 0)
        sample = dict(mode='digits', found=dict(value='123'), packet_type='D')
        state.accept(sample)
        self.assertTrue(state.active)
        state.accept(sample)
        self.assertFalse(state.active)
        self.assertTrue(state.status.startswith('PASS'))

    def test_barcode_fallback_runs_after_gray_failure(self):
        calls = []
        def decode(image):
            calls.append(image)
            return [SimpleNamespace(type='CODE128', data=b'123')] if len(calls) == 4 else []
        with patch.dict(sys.modules, {'pyzbar.pyzbar': SimpleNamespace(decode=decode)}):
            found = recognition.read_codes(np.full((40, 200, 3), 180, np.uint8), 'barcode')
        self.assertEqual(found['value'], '123')
        self.assertEqual(len(calls), 5)


if __name__ == '__main__':
    unittest.main()
