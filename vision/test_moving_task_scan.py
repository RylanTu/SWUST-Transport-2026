"""Exercise the moving QR worker without opening a camera or serial port."""
import ast
from collections import deque
from pathlib import Path
import os
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch
from types import ModuleType, SimpleNamespace


def scanner_scope():
    tree = ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
    node = next(node for node in tree.body
                if isinstance(node, ast.ClassDef) and node.name == 'MovingTaskScanner')
    scope = dict(threading=threading, time=time, os=os, Path=Path, deque=deque,
                 __file__=str(Path(__file__).with_name('SWUST2026.py')),
                 RecognitionError=RuntimeError, cv2=Mock(error=RuntimeError),
                 task_valid=lambda value: value == '156+123+516+231',
                 crop_roi=lambda frame, roi: frame,
                 task_scan_frame=lambda frame: frame,
                 archive_result=Mock(), QRFrameRecorder=Mock())
    exec(compile(ast.Module(body=[node], type_ignores=[]), '<scanner>', 'exec'), scope)
    return scope


class MovingTaskScannerTests(unittest.TestCase):
    def test_scan_cache_resizes_before_queueing(self):
        tree = ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                    and n.name == 'task_scan_frame')
        cv2 = SimpleNamespace(resize=Mock(return_value='small'), INTER_AREA=3)
        scope = dict(cv2=cv2)
        exec(compile(ast.Module(body=[node], type_ignores=[]), '<frame>', 'exec'), scope)
        frame = SimpleNamespace(shape=(1080, 1920, 3))
        self.assertEqual(scope['task_scan_frame'](frame), 'small')
        cv2.resize.assert_called_once_with(frame, (960, 540), interpolation=3)
        self.assertEqual(scanner_scope()['MovingTaskScanner']().frames.maxlen, 48)

    def test_fast_qr_uses_960_by_540_zbar_only(self):
        tree = ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node = next(node for node in tree.body
                    if isinstance(node, ast.FunctionDef) and node.name == 'read_moving_task_qr')
        cv2 = SimpleNamespace(resize=Mock(return_value='small'),
                              cvtColor=Mock(return_value='gray'),
                              INTER_AREA=3, COLOR_BGR2GRAY=6)
        scope = dict(cv2=cv2, RecognitionError=RuntimeError,
                     task_valid=lambda value: value == '156+123+516+231',
                     result=lambda kind, value: {'kind': kind, 'value': value})
        exec(compile(ast.Module(body=[node], type_ignores=[]), '<fast-qr>', 'exec'), scope)
        zbar = ModuleType('pyzbar.pyzbar')
        zbar.ZBarSymbol = SimpleNamespace(QRCODE=64)
        zbar.decode = Mock(return_value=[SimpleNamespace(
            data=b'156+123+516+231')])
        with patch.dict(sys.modules, {'pyzbar': ModuleType('pyzbar'),
                                      'pyzbar.pyzbar': zbar}):
            found = scope['read_moving_task_qr'](SimpleNamespace(shape=(1080, 1920, 3)))
        self.assertEqual(found['value'], '156+123+516+231')
        cv2.resize.assert_called_once_with(unittest.mock.ANY, (960, 540),
                                           interpolation=cv2.INTER_AREA)
        zbar.decode.assert_called_once_with('gray', symbols=[zbar.ZBarSymbol.QRCODE])

    def test_first_valid_frame_confirms_while_motion_continues(self):
        scope = scanner_scope()
        capture = Mock()
        capture.isOpened.return_value = True
        def read_frame():
            time.sleep(0.005)
            return True, object()
        capture.read.side_effect = read_frame
        task = {'kind': 'qr', 'value': '156+123+516+231'}
        scope['read_moving_task_qr'] = Mock(side_effect=[None, task])
        worker = scope['MovingTaskScanner']()
        self.assertTrue(worker.start(capture))
        worker.decode_thread.join(2)
        worker.capture_thread.join(2)
        self.assertFalse(worker.running())
        self.assertEqual(worker.snapshot(), (task['value'], None))
        self.assertGreaterEqual(capture.read.call_count, 2)
        self.assertEqual(scope['read_moving_task_qr'].call_count, 2)
        capture.release.assert_called_once()
        scope['archive_result'].assert_called_once()

    def test_camera_failure_is_reported_for_station_fallback(self):
        scope = scanner_scope()
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (False, None)
        scope['read_moving_task_qr'] = Mock()
        worker = scope['MovingTaskScanner']()
        worker.start(capture)
        worker.capture_thread.join(2)
        worker.decode_thread.join(2)
        self.assertEqual(worker.snapshot(), (None, 'FRAME ERROR'))
        capture.release.assert_called_once()

    def test_recorded_frames_can_finish_decoding_after_camera_moves_on(self):
        scope = scanner_scope()
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.side_effect = [(True, object()), (False, None)]
        task = {'kind': 'qr', 'value': '156+123+516+231'}
        def slow_decode(*args, **kwargs):
            time.sleep(0.02)
            return task
        scope['read_moving_task_qr'] = slow_decode
        worker = scope['MovingTaskScanner']()
        worker.start(capture)
        worker.capture_thread.join(2)
        worker.decode_thread.join(2)
        self.assertEqual(worker.snapshot()[0], task['value'])
        self.assertEqual(capture.read.call_count, 2)

    def test_twenty_captured_frames_are_decoded_until_one_succeeds(self):
        scope = scanner_scope()
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.side_effect = [(True, object()) for _ in range(20)] + [(False, None)]
        task = {'kind': 'qr', 'value': '156+123+516+231'}
        def decode(frame):
            time.sleep(0.005)
            return task if worker.decoded == 19 else None
        scope['read_moving_task_qr'] = decode
        worker = scope['MovingTaskScanner']()
        worker.start(capture)
        worker.capture_thread.join(2)
        worker.decode_thread.join(2)
        self.assertEqual(worker.snapshot()[0], task['value'])
        self.assertEqual(worker.captured, 20)
        self.assertEqual(worker.decoded, 20)
        self.assertEqual(worker.dropped, 0)

    def test_prefetch_is_cached_until_station_requests_task(self):
        tree = ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node = next(node for node in tree.body
                    if isinstance(node, ast.ClassDef) and node.name == 'SerialInterruptHandler')
        sent = Mock()
        scope = dict(time=time, task_cap=None, A=[], send_data=sent,
                     MSG_TASK=ord('Q'), KINDS={},
                     COLOR_CALIBRATION=SimpleNamespace(active=False),
                     MovingTaskScanner=Mock)
        exec(compile(ast.Module(body=[node], type_ignores=[]), '<handler>', 'exec'), scope)
        handler = scope['SerialInterruptHandler']()
        scanner = handler.task_scanner
        scanner.running.side_effect = [False, True]
        scanner.snapshot.return_value = (None, None)
        handler.handle_serial_data('q')
        scanner.start.assert_called_once_with(None)
        sent.assert_not_called()
        handler.handle_serial_data('1')
        sent.assert_not_called()
        scanner.snapshot.return_value = ('156+123+516+231', None)
        handler.deliver_task_if_ready()
        sent.assert_called_once_with('156+123+516+231', ord('Q'))
        self.assertEqual(scope['A'], list('156+123+516+231'))
        handler.deliver_task_if_ready()
        self.assertEqual(sent.call_count, 1)


if __name__ == '__main__':
    unittest.main()
