import unittest
import os
import threading
import time
from unittest.mock import Mock, patch
from qr_frame_queue import QRFrameQueue


class FrameQueueTests(unittest.TestCase):
    def test_two_connections_process_every_frame_once(self):
        from test_moving_task_scan import scanner_scope
        scope = scanner_scope()
        seen, active, peak = [], [0], [0]
        lock = threading.Lock()
        def decode(frame):
            with lock:
                seen.append(frame)
                active[0] += 1
                peak[0] = max(peak[0], active[0])
            time.sleep(.003)
            with lock:
                active[0] -= 1
            return None
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.side_effect = [(True, str(i).encode()) for i in range(200)] + [(False, None)]
        scope['read_moving_task_qr'] = Mock()
        with patch.dict(os.environ, SWUST_QR_WORKER_URL='http://localhost:18978', SWUST_WORKER_TOKEN='test'), patch('qr_remote.RemoteQR.decode', side_effect=decode):
            scanner = scope['MovingTaskScanner']()
            scanner.start(capture)
            scanner.decode_thread.join(5)
            scanner.capture_thread.join(5)
            self.assertFalse(scanner.running())
            self.assertEqual(scanner.decoded, 200)
            self.assertEqual(scanner.dropped, 0)
            self.assertEqual(set(seen), {str(i).encode() for i in range(200)})
            self.assertEqual(len(seen), 200)
            self.assertEqual(peak[0], 2)
            self.assertIsNone(scanner.frames.file)

    def test_no_overwrite_and_cleanup(self):
        queue = QRFrameQueue()
        try:
            for i in range(1000):
                queue.append((i, ('frame%d' % i).encode()))
            self.assertEqual(len(queue), 1000)
            spool = queue.file
            for i in range(1000):
                self.assertEqual(queue.popleft(), (i, ('frame%d' % i).encode()))
            self.assertEqual(len(queue), 0)
        finally:
            queue.clear()
        self.assertTrue(spool.closed)
        queue.append((1001, b'new session'))
        self.assertEqual(queue.popleft(), (1001, b'new session'))
        queue.clear()
