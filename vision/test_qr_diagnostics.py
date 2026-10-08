import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch
from qr_diagnostics import QRFrameRecorder


class QRDiagnosticsTests(unittest.TestCase):
    def test_sampling_is_bounded_and_expired_window_does_not_restart(self):
        now = [0.0]
        with patch.dict(os.environ, {'SWUST_QR_DIAGNOSTICS': '1'}), \
             patch('qr_diagnostics.threading.Thread'):
            recorder = QRFrameRecorder(clock=lambda: now[0], limit=2)
            recorder.submit('raw', 'input')
            recorder.submit('raw', 'input')
            self.assertEqual(recorder.accepted, 1)
            now[0] = .25
            recorder.submit('raw', 'input')
            now[0] = 20
            recorder.submit('raw', 'input')
            self.assertEqual(recorder.accepted, 2)
            recorder.close()

    def test_full_queue_drops_evidence_without_blocking_capture(self):
        now = [0.0]
        with patch.dict(os.environ, {'SWUST_QR_DIAGNOSTICS': '1'}), \
             patch('qr_diagnostics.threading.Thread'):
            recorder = QRFrameRecorder(clock=lambda: now[0])
            for i in range(8):
                now[0] = i*.25
                recorder.submit('raw', 'input')
            self.assertEqual(recorder.accepted, 4)
            self.assertEqual(recorder.dropped, 4)

    def test_disk_error_does_not_escape_into_scan(self):
        fake_cv2 = Mock()
        fake_cv2.imwrite.side_effect = OSError('disk full')
        with tempfile.TemporaryDirectory() as folder, \
             patch.dict('sys.modules', {'cv2': fake_cv2}):
            recorder = QRFrameRecorder(folder=folder)
            recorder.pending.put((1, 0.0, Mock(shape=(1080,1920,3)), Mock(shape=(540,960,3))))
            recorder.done.set()
            recorder._write()
            self.assertFalse(recorder.enabled)
            self.assertEqual(recorder.written, 0)

    def test_disabled_recorder_creates_no_files_or_thread(self):
        with tempfile.TemporaryDirectory() as folder, \
             patch.dict(os.environ, {'SWUST_QR_DIAGNOSTICS': '0'}):
            recorder = QRFrameRecorder(folder=folder)
            recorder.submit('raw', 'input')
            self.assertIsNone(recorder.worker)
            self.assertEqual(list(Path(folder).iterdir()), [])


if __name__ == '__main__':
    unittest.main()
