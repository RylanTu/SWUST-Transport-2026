"""Verify production deployment independently of neighboring vision modules."""
import ast
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


class SingleFileTests(unittest.TestCase):
    def test_task_reply_without_camera_dependencies(self):
        import os
        import re
        import time
        from types import SimpleNamespace
        from unittest.mock import Mock
        tree = ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        names = {'RecognitionError', 'StableResult', 'task_valid', 'scan_camera',
                 'run_recognition', 'run_erweima', 'make_frame'}
        nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
        scope = dict(os=os, re=re, time=time, Path=Path, KINDS={'K': 'qr'}, cap=None, cap2=None,
                     __file__=str(Path(__file__).with_name('SWUST2026.py')))
        exec(compile(ast.Module(body=nodes, type_ignores=[]), '<vision>', 'exec'), scope)
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (True, object())
        recognizer = Mock()
        recognizer.recognize.side_effect = [
            {'value': '111+123+111+231'}, None, {'value': '156+123+516+231'}]
        scope.update(cv2=SimpleNamespace(VideoCapture=Mock(return_value=capture), error=RuntimeError),
                     Recognizer=Mock(return_value=recognizer), crop_roi=lambda f, roi: f,
                     open_camera=Mock(return_value=capture))
        found, frame = scope['scan_camera']('K', task_only=True)
        self.assertEqual(capture.read.call_count, 2)
        capture.release.assert_called_once()
        port = Mock()
        scope.update(ser=port, scan_camera=lambda *a, **kw: (found, frame))
        def archive(*args):
            port.write.assert_called_once_with(scope['make_frame']('Q', found['value']))
            raise OSError('disk full')
        scope['archive_result'] = archive
        self.assertTrue(scope['run_erweima']())
        self.assertEqual(port.write.call_count, 1)

    def test_task_accepts_qr_or_barcode_and_rejects_invalid_data(self):
        import time
        import re
        from unittest.mock import Mock
        folder = Path(__file__).resolve().parent
        for filename in ('SWUST2026.py', 'recognition.py'):
            tree = ast.parse((folder/filename).read_text(encoding='utf-8'))
            names = {'RecognitionError', 'StableResult', 'task_valid', 'scan_camera'}
            nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
            for source_kind in ('qr', 'barcode'):
                with self.subTest(file=filename, source=source_kind):
                    capture = Mock()
                    capture.isOpened.return_value = True
                    capture.read.return_value = (True, object())
                    recognizer = Mock()
                    valid = {'value': '156+123+516+231', 'kind': source_kind}
                    results = [{'value': 'invalid'}, {'value': '111+123+111+231'}]
                    results += [valid] if source_kind == 'qr' else [None, valid]
                    recognizer.recognize.side_effect = results
                    scope = dict(time=time, re=re, KINDS={'K': 'qr'},
                                 open_camera=Mock(return_value=capture), Recognizer=Mock(return_value=recognizer),
                                 crop_roi=lambda frame, roi: frame)
                    exec(compile(ast.Module(body=nodes, type_ignores=[]), '<vision>', 'exec'), scope)
                    found, _ = scope['scan_camera']('K', task_only=True)
                    self.assertEqual(found, valid)
                    self.assertEqual(capture.read.call_count, 2)
                    self.assertEqual([c.args[1] for c in recognizer.recognize.call_args_list],
                                     ['qr', 'barcode', 'qr'] + ([] if source_kind == 'qr' else ['barcode']))
                    capture.release.assert_called_once()

    def test_barcode_immediate_and_ocr_requires_consistency(self):
        import time
        from types import SimpleNamespace
        from unittest.mock import Mock
        folder = Path(__file__).resolve().parent
        for filename in ('SWUST2026.py', 'recognition.py'):
            tree = ast.parse((folder/filename).read_text(encoding='utf-8'))
            names = {'RecognitionError', 'StableResult', 'scan_camera'}
            nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
            for command in ('B', 'D', 'T'):
                with self.subTest(file=filename, command=command):
                    capture = Mock()
                    capture.isOpened.return_value = True
                    capture.read.return_value = (True, object())
                    recognizer = Mock()
                    values = ['A'] if command == 'B' else ['A', None, 'B', 'C', 'B', 'B']
                    recognizer.recognize.side_effect = [None if v is None else {'value': v} for v in values]
                    scope = dict(time=time, KINDS={'B': 'barcode', 'D': 'digits', 'T': 'text'},
                                 open_camera=Mock(return_value=capture), Recognizer=Mock(return_value=recognizer),
                                 crop_roi=lambda frame, roi: frame)
                    exec(compile(ast.Module(body=nodes, type_ignores=[]), '<vision>', 'exec'), scope)
                    found, _ = scope['scan_camera'](command)
                    self.assertEqual(found['value'], values[-1])
                    self.assertEqual(capture.read.call_count, len(values))
                    capture.release.assert_called_once()

    def test_embedded_recognizers_match_test_library(self):
        folder = Path(__file__).resolve().parent
        embedded = ast.parse((folder/'SWUST2026.py').read_text(encoding='utf-8'))
        library = ast.parse((folder/'recognition.py').read_text(encoding='utf-8'))
        definitions = {n.name: n for n in embedded.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
        for node in library.body:
            if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name != 'main':
                self.assertEqual(ast.dump(node), ast.dump(definitions[node.name]), node.name)
        gui = {'imshow', 'waitKey', 'namedWindow', 'destroyAllWindows', 'getWindowProperty'}
        for node in ast.walk(embedded):
            if isinstance(node, ast.ImportFrom):
                self.assertNotIn(node.module, ('recognition', 'camera_preview'))
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                self.assertNotIn(node.func.attr, gui)
        # Ubuntu 18.04's default Python syntax compatibility.
        ast.parse((folder/'SWUST2026.py').read_text(encoding='utf-8'), feature_version=(3, 6))

    def test_only_production_file_with_mock_uart(self):
        source = Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8')
        runner = '''
import runpy, sys, types
import cv2, numpy as np
class Port:
    port = '/dev/ttyUSB0'
    is_open = True
    pending = True
    writes = []
    @property
    def in_waiting(self): return 4 if self.pending else 0
    def readline(self):
        self.pending = False
        return b'end\\n'
    def write(self, data): self.writes.append(data)
    def close(self): self.is_open = False
port = Port()
sys.modules['serial'] = types.SimpleNamespace(Serial=lambda **kw: port,
    EIGHTBITS=8, STOPBITS_ONE=1, PARITY_NONE='N')
# Block local dependencies, even if they are installed elsewhere.
sys.modules['recognition'] = None
sys.modules['camera_preview'] = None
def forbidden(*args, **kwargs): raise AssertionError('Unexpected camera/GUI access')
for name in ['VideoCapture', 'imshow', 'waitKey', 'destroyAllWindows']:
    setattr(cv2, name, forbidden)
service = runpy.run_path('SWUST2026.py', run_name='__main__')
assert not port.is_open
assert len(port.writes) == 1 and len(port.writes[0]) == 19
assert port.writes[0][1:7] == b'Sready'
assert service['task_valid']('156+123+516+231')
assert not service['task_valid']('111+123+111+231')
frame = np.full((300,300,3), 255, np.uint8)
cv2.rectangle(frame, (50,50), (250,250), (0,0,0), -1)
assert service['read_shape'](frame)['value'] == 'SQUARE'
stable = service['StableResult'](3)
assert [stable.update(v) for v in ['A','A',None,'B','B','B']] == [None,None,None,None,None,'B']
try: service['make_frame']('T','字'*6)
except service['RecognitionError']: pass
else: raise AssertionError('Oversized reply accepted')
# Reject an invalid task, then return on the very first valid frame.
class Capture:
    reads = 0
    released = False
    def isOpened(self): return True
    def set(self, *args): return True
    def read(self):
        self.reads += 1
        return True, frame
    def release(self): self.released = True
capture = Capture()
cv2.VideoCapture = lambda *args: capture
scope = service['scan_camera'].__globals__
class TaskRecognizer:
    def __init__(self, *args): pass
    def recognize(self, *args):
        return {'value': '111+123+111+231' if capture.reads == 1 else '156+123+516+231'}
scope['Recognizer'] = TaskRecognizer
found, evidence = service['scan_camera']('K', task_only=True)
assert capture.reads == 2 and capture.released
assert found['value'] == '156+123+516+231'
# UART reply precedes storage; disk failure must not send a contradictory E.
scope = service['run_recognition'].__globals__
scope['scan_camera'] = lambda *args, **kw: (found, frame)
port.writes.clear()
def failed_archive(*args):
    assert len(port.writes) == 1 and port.writes[0][1] == ord('Q')
    raise OSError('disk full')
scope['archive_result'] = failed_archive
assert service['run_erweima']()
assert len(port.writes) == 1
print('SINGLE FILE OK')
'''
        with tempfile.TemporaryDirectory() as folder:
            Path(folder, 'SWUST2026.py').write_text(source, encoding='utf-8')
            Path(folder, 'runner.py').write_text(runner, encoding='utf-8')
            result = subprocess.run([sys.executable, 'runner.py'], cwd=folder,
                                    capture_output=True, text=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
        self.assertIn('SINGLE FILE OK', result.stdout)


if __name__ == '__main__':
    unittest.main(verbosity=2)
