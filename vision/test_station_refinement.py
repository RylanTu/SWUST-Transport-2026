"""任务阶段选算法、重试继承、线程隔离和模式回包校验；不连接硬件。"""
import json
import os
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import Mock, patch
from station_refinement import current_refinement, refinement_scope


class RefinementTests(unittest.TestCase):
    def test_thread_isolation_and_exception_restore(self):
        barrier = threading.Barrier(2)
        def run(mode):
            with refinement_scope(mode):
                barrier.wait(timeout=2)
                return current_refinement()
        with ThreadPoolExecutor(2) as pool:
            self.assertEqual(list(pool.map(run, ['edge', 'polar'])), ['edge', 'polar'])
        with self.assertRaises(RuntimeError):
            with refinement_scope('polar'):
                raise RuntimeError('test')
        self.assertEqual(current_refinement(), 'edge')
        with self.assertRaises(ValueError):
            with refinement_scope('unknown'):
                pass

    def test_actual_ring_refiner_uses_polar_only_when_selected(self):
        import cv2
        import numpy as np
        from station_ring import refine_ring_center
        image = np.full((1080,1440,3),210,np.uint8)
        for radius in (60,78,96):
            cv2.circle(image,(720,540),radius,(30,30,30),3)
        with patch('station_ring_polar.polar_center', return_value=((720.,540.,96.), True)) as polar:
            for mode in ('edge','polar','edge'):
                polar.reset_mock()
                with refinement_scope(mode):
                    _, accepted = refine_ring_center(image,(720.,540.,96.))
                self.assertTrue(accepted)
                self.assertEqual(polar.call_count, int(mode == 'polar'))

    def test_handshake_mode_repeats_and_resets(self):
        from SWUST2026 import VisionService
        service = VisionService(Mock(in_waiting=0), Mock(), Mock())
        service.serial.send = Mock()
        seen = []
        with patch('held_station_profile.load_held_station', return_value={'camera':{}, 'target':[320,240]}), patch('SWUST2026.run_station_center', side_effect=lambda *a, **k: seen.append(current_refinement())):
            for suffix, expected in [(',M,P','polar'),(',M,E','edge'),(',M','edge')]:
                service.handle_command('#H,00000001,155.2'+suffix)
                for _ in range(3):
                    service.handle_command('7')
                self.assertEqual(seen[-3:], [expected]*3)
        self.assertEqual(current_refinement(), 'edge')

    def test_remote_transmits_mode_and_rejects_wrong_mode(self):
        from station_remote import locate
        from station_batch_protocol import profile_digest
        cameras = Mock()
        cameras.station_native.batch.return_value = [b'jpeg']*5
        response = Mock()
        def http(request, **kwargs):
            self.assertEqual(request.get_header('X-station-refinement'), 'polar')
            reply = dict(ok=True, request_id=request.get_header('X-request-id'),
                         calibration_sha256=profile_digest({},[320,240]),
                         centers=[[320,240]]*5, center=[320,240], refinement='edge')
            response.__enter__ = Mock(return_value=Mock(read=Mock(return_value=json.dumps(reply).encode())))
            response.__exit__ = Mock(return_value=False)
            return response
        with patch.dict(os.environ, SWUST_STATION_BATCH_URL='http://unused', SWUST_WORKER_TOKEN='test'), patch('station_remote.prepare', return_value=cameras.station_native), patch('station_remote.urlopen', side_effect=http), refinement_scope('polar'):
            self.assertIsNone(locate(cameras, {}, [320,240]))
            self.assertEqual(current_refinement(), 'polar')  # 本地回退仍沿用请求模式

if __name__ == '__main__':
    unittest.main()
