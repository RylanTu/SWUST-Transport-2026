"""三圆复核故障回归：协议量化、协商重置、实拍错误种子。全程无硬件。"""
import json
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
import cv2
import numpy as np
from held_station_profile import held_metric_packet
from station_batch_protocol import average_centers
from station_refinement import refinement_scope

ROOT = Path(__file__).resolve().parents[1]


class MetricPacketTests(unittest.TestCase):
    def test_old_quantization_reproduces_extra_move(self):
        camera = {'body_mm_from_working_pixel': [[1, 0], [0, 1]]}
        for residual in ([.64581453, 1.87239968], [1.73991934, 1.98418542]):
            old = held_metric_packet(residual, [0, 0], camera, False)
            self.assertGreater((int(old[4:8])-238)*1.1805555, 2)
            new = held_metric_packet(residual, [0, 0], camera, False, True)
            decoded = (np.array([int(new[:4]), int(new[4:8])])-5000)*.1
            self.assertTrue(np.all(np.abs(decoded) <= 2))
            np.testing.assert_allclose(decoded, residual, atol=.05)
            self.assertEqual(new[8:], '2B+0000')

    def test_signed_range_and_nonfinite(self):
        camera = {'body_mm_from_working_pixel': [[1, 0], [0, 1]]}
        for motion in ([0, 0], [-40, 30], [-500, 499.9], [2.11, -2.11]):
            packet = held_metric_packet(motion, [0, 0], camera, False, True)
            decoded = (np.array([int(packet[:4]), int(packet[4:8])])-5000)*.1
            np.testing.assert_allclose(decoded, motion, atol=.05)
        for motion in ([500, 0], [-501, 0], [float('nan'), 0]):
            with self.assertRaises(ValueError):
                held_metric_packet(motion, [0, 0], camera, False, True)

    def test_handshake_precision_resets_and_reaches_detector(self):
        from SWUST2026 import VisionService
        service = VisionService(Mock(in_waiting=0), Mock(), Mock())
        service.serial.send = Mock()
        with patch('held_station_profile.load_held_station', return_value={'camera': {}, 'target': [320, 240]}), patch('SWUST2026.run_station_center') as detect:
            for suffix, enabled in [(',M,P,D', True), (',M,P', False), (',M,E,D', True), ('', False)]:
                service.handle_command('#H,00000001,155.2'+suffix)
                service.handle_command('7')
                self.assertEqual(detect.call_args.kwargs['metric_tenths'], enabled)
            service.handle_command('#H,00000001,155.2,M,P,UNKNOWN')
            self.assertIsNone(service.held_station)
            self.assertFalse(service.station_metric_tenths)


class RecordedRingTests(unittest.TestCase):
    def test_two_outer_rings_do_not_invent_missing_middle(self):
        from station_ring import find_station_center
        image = np.full((1080, 1920, 3), 210, np.uint8)
        for x in (405, 1010):
            for radius in (60, 78, 96):
                cv2.circle(image, (x+240, 560), radius, (20, 20, 20), 3)
        with refinement_scope('polar'):
            result = find_station_center(image, target=[315, 249])
        self.assertTrue(result is None or result.get('kind') == 'search')

    def test_three_rejected_batches_keep_all_five_frames(self):
        from station_ring import find_station_center
        from vision_targets import station_view
        profile = ROOT/'output/two-camera-calibration-20261029/held_station_manual_motion.json'
        archive = ROOT/'output/station-batch-worker/captures'
        if not profile.exists():
            self.skipTest('需要本机留存实拍和标定')
        config = json.loads(profile.read_text(encoding='utf8'))
        for key in ('967d0ea5', '06315e8c', '4dc2ed16'):
            folders = list(archive.glob('*'+key+'*'))
            if not folders:
                self.skipTest('缺少实拍 '+key)
            points = []
            for index in range(5):
                frame = cv2.imread(str(folders[0]/f'frame-{index}.jpg'))
                self.assertIsNotNone(frame)
                view = station_view(frame, True, config['target'], config['camera'])
                with refinement_scope('polar'):
                    result = find_station_center(view, target=config['target'])
                self.assertIsNotNone(result)
                points.append([result['u'], result['v']])
            mean = average_centers(points)  # 原有4像素门槛，五帧均须有效。
            self.assertLess(np.max(np.ptp(points, axis=0)), .5)
            # 相邻正常帧给出约315.9/249.1；这是回归参照，不是毫米真值。
            np.testing.assert_allclose(mean, [315.9, 249.1], atol=.4)


if __name__ == '__main__':
    unittest.main()
