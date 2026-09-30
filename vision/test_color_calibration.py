"""Synthetic HSV and disk-failure checks; no camera, UART or motors are opened."""
import ast
import json
import os
from pathlib import Path
import re
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
import recognition as r


def points(h, s=200, v=160, count=400):
    return np.tile((h, s, v), (count, 1)).astype(np.uint8)


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name)/'colors.json'
        self.cal = r.ColorCalibration(self.path)

    def test_save_reload_separate_groups_and_runtime_masks(self):
        self.cal.begin()
        for group, code, hue in [('material', '1', 5), ('material', '2', 25), ('ring', '4', 60)]:
            quality, coverage = self.cal.sample(group, code, points(hue))
            self.assertEqual((quality, coverage), (100, 100))
            self.cal.preview(group, code, points(hue))
        self.cal.save()
        self.assertFalse(self.cal.active)
        loaded = r.ColorCalibration(self.path)
        self.assertIsNone(loaded.load_error)
        self.assertEqual(loaded.saved, self.cal.saved)
        self.assertNotEqual(loaded.ranges('material')['1'], loaded.ranges('ring')['1'])
        with patch.object(r, 'COLOR_CALIBRATION', loaded):
            frame = cv2.cvtColor(points(5).reshape(20, 20, 3), cv2.COLOR_HSV2BGR)
            self.assertEqual(r.read_color(frame)['value'], '1')
            self.assertEqual(cv2.countNonZero(r.color_mask(points(5).reshape(20, 20, 3), '1')), 400)

    def test_red_wrap_and_black_ignores_hue(self):
        self.cal.begin()
        red = np.concatenate([points(179), points(0), points(1)])
        self.cal.sample('material', '1', red)
        self.assertEqual(len(self.cal.ranges(draft=True)['1']), 2)
        self.assertEqual(self.cal.preview('material', '1', red)[2], '1')
        black = points(90, 0, 25)
        self.cal.sample('material', '5', black)
        self.assertEqual(self.cal.preview('material', '5', black)[2], '5')

    def test_bad_quality_and_blue_cyan_conflict_cannot_save(self):
        self.cal.begin()
        with self.assertRaisesRegex(r.RecognitionError, 'QUALITY'):
            self.cal.sample('material', '1', points(0, 0, 255))
        self.cal.sample('material', '3', points(105, 150))
        with self.assertRaisesRegex(r.RecognitionError, 'CONFLICT'):
            self.cal.preview('material', '3', points(105, 150))
        with self.assertRaisesRegex(r.RecognitionError, 'VERIFY'):
            self.cal.save()
        self.assertFalse(self.path.exists())

    def test_cancel_and_defaults_do_not_touch_saved_file(self):
        self.cal.begin()
        self.cal.sample('material', '1', points(5))
        self.cal.preview('material', '1', points(5))
        self.cal.save()
        original = self.path.read_bytes()
        self.cal.begin()
        self.cal.reset('material')
        self.cal.cancel()
        self.assertEqual(self.path.read_bytes(), original)
        self.cal.begin()
        self.cal.reset('material')
        self.cal.save()
        self.assertEqual(self.cal.saved, self.cal.defaults())

    def test_atomic_replace_failure_preserves_saved_and_draft(self):
        self.cal.begin()
        self.cal.reset('material')
        self.cal.save()
        original = self.path.read_bytes()
        self.cal.begin()
        self.cal.sample('material', '1', points(5))
        self.cal.preview('material', '1', points(5))
        with patch.object(r.os, 'replace', side_effect=OSError('disk full')):
            with self.assertRaises(OSError):
                self.cal.save()
        self.assertEqual(self.path.read_bytes(), original)
        self.assertTrue(self.cal.active)
        self.assertEqual(list(self.path.parent.glob('*.tmp')), [])

    def test_tune_cycles_and_requires_new_preview(self):
        self.cal.begin()
        self.cal.sample('material', '1', points(5))
        self.cal.preview('material', '1', points(5))
        for expected in (6, 10, 3):
            self.cal.tune('material', '1', 0)
            self.assertEqual(self.cal.margins[0], expected)
            self.assertNotIn(('material', '1'), self.cal.verified)

    def test_invalid_config_falls_back_and_can_be_repaired(self):
        for data in [[], {'version': 8}, {'version': 1, 'groups': []}]:
            self.path.write_text(json.dumps(data))
            loaded = r.ColorCalibration(self.path)
            self.assertIsNotNone(loaded.load_error)
            self.assertEqual(loaded.saved, loaded.defaults())

    def test_changed_camera_controls_fail_explicitly_and_release(self):
        self.cal.saved['groups']['material']['controls'] = {'exposure': 120}
        capture = Mock()
        capture.set.return_value = False
        with patch.object(r, 'COLOR_CALIBRATION', self.cal), patch.object(cv2, 'VideoCapture', return_value=capture):
            with self.assertRaisesRegex(r.RecognitionError, 'CONTROL'):
                r.open_camera('/dev/video0')
        capture.release.assert_called_once()

    def production_scope(self):
        tree = ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        names = {'capture_calibration_points', 'calibration_reply', 'handle_color_calibration',
                 'SerialInterruptHandler', 'receive_data', 'classify_hsv_roi'}
        nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
        scope = dict(r.__dict__)
        scope.update(COLOR_CALIBRATION=self.cal, cap=None, cap2=None, ser=Mock(),
                     _serial_pending='', MSG_STATUS=ord('S'), MSG_ERROR=ord('E'),
                     send_data=Mock(), run_recognition=Mock(), run_erweima=Mock(),
                     MovingTaskScanner=Mock())
        exec(compile(ast.Module(body=nodes, type_ignores=[]), '<production>', 'exec'), scope)
        return scope

    def test_protocol_session_dedup_and_normal_tasks_blocked(self):
        scope = self.production_scope()
        handler = scope['SerialInterruptHandler']()
        handler.handle_serial_data('~0001111')
        self.assertTrue(self.cal.active)
        first = scope['ser'].write.call_args.args[0]
        handler.handle_serial_data('~0001111')
        self.assertEqual(scope['ser'].write.call_args.args[0], first)
        handler.handle_serial_data('1')
        scope['run_erweima'].assert_not_called()
        handler.handle_serial_data('~0002511')
        self.assertFalse(self.cal.active)
        self.assertEqual(scope['ser'].write.call_args.args[0][6], ord('X'))

    def test_partial_calibration_command_is_not_executed(self):
        scope = self.production_scope()
        scope['ser'].in_waiting = 1
        scope['ser'].readline.side_effect = [b'~123', b'4211\n', b'h~1235511\n']
        self.assertIsNone(scope['receive_data']())
        self.assertEqual(scope['receive_data'](), '~1234211')
        self.assertEqual(scope['receive_data'](), 'h')
        scope['ser'].in_waiting = 0
        self.assertEqual(scope['receive_data'](), '~1235511')

    def test_multiframe_capture_closes_camera_and_unified_roi_classifier(self):
        self.cal.begin()
        scope = self.production_scope()
        hsv = np.full((100, 100, 3), (5, 200, 160), np.uint8)
        frame = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        capture = Mock()
        capture.read.return_value = True, frame
        capture.get.return_value = 0
        scope['open_camera'] = Mock(return_value=capture)
        samples = scope['capture_calibration_points']('material')
        self.assertEqual(capture.read.call_count, 17)
        capture.release.assert_called_once()
        self.cal.sample('material', '1', samples)
        self.cal.preview('material', '1', samples)
        self.cal.save()
        scope['color_mask'] = lambda hsv, code, group='material': color_mask_for(self.cal, hsv, code, group)
        self.assertEqual(scope['classify_hsv_roi'](frame), '1')


def color_mask_for(calibration, hsv, code, group):
    with patch.object(r, 'COLOR_CALIBRATION', calibration):
        return r.color_mask(hsv, code, group)


if __name__ == '__main__':
    unittest.main(verbosity=2)
