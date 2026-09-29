"""Station alignment must use the middle printed ring and fail closed."""

import unittest
import ast
import os
import time
from pathlib import Path
from unittest.mock import Mock

import cv2
import numpy as np

from station_ring import (find_station_center, fine_station_crop,
                          coarse_packet_center, station_coarse_packet)


class StationRingTests(unittest.TestCase):
    def test_coarse_chooses_middle_of_three_dim_rings(self):
        image = np.full((480, 640, 3), 125, np.uint8)
        for x, y in ((113, 89), (320, 80), (523, 71)):
            for radius in (35, 48, 60):
                cv2.circle(image, (x, y), radius, (70, 70, 70), 2)
        result = find_station_center(image)
        self.assertIsNotNone(result)
        self.assertEqual(len(result['circles']), 3)
        self.assertAlmostEqual(result['u'], 320, delta=8)
        self.assertAlmostEqual(result['v'], 80, delta=8)
        self.assertAlmostEqual(result['line_angle_deg'], -2.5, delta=1.5)

    def test_coarse_rejects_only_side_rings(self):
        image = np.full((480, 640, 3), 125, np.uint8)
        for x, y in ((113, 89), (523, 71)):
            for radius in (35, 48, 60):
                cv2.circle(image, (x, y), radius, (70, 70, 70), 2)
        self.assertIsNone(find_station_center(image))

    def test_coarse_keeps_three_rings_when_chassis_is_tilted(self):
        image = np.full((480, 640, 3), 125, np.uint8)
        for x, y in ((113, 101), (320, 137), (523, 173)):
            for radius in (35, 48, 60):
                cv2.circle(image, (x, y), radius, (70, 70, 70), 2)
        result = find_station_center(image)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['line_angle_deg'], 10, delta=1.5)

    def test_fine_reports_packet_coordinates(self):
        image = np.full((1080, 1920, 3), 125, np.uint8)
        for radius in (120, 180):
            cv2.circle(image, (955, 519), radius, (55, 55, 55), 5)
        result = find_station_center(image, fine=True)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['u'], 955, delta=12)
        self.assertAlmostEqual(result['v'], 519, delta=12)

    def test_fine_crop_puts_material_target_at_fine_packet_origin(self):
        frame = np.zeros((2464, 3264, 3), np.uint8)
        # The shared (340,140) working pixel maps to this sensor location.
        sensor_x = round((340 - 2) * 3264 / 636)
        sensor_y = round(140 * 2464 / 480)
        frame[sensor_y, sensor_x] = 255
        crop = fine_station_crop(frame, (340, 140))
        self.assertEqual(crop.shape, (1080, 1920, 3))
        ys, xs = np.where(crop[:, :, 0] > 0)
        self.assertEqual(len(xs), 1)
        self.assertAlmostEqual(xs[0], 955, delta=1)
        self.assertAlmostEqual(ys[0], 519, delta=1)

    def test_coarse_packet_uses_shared_material_target(self):
        self.assertEqual(coarse_packet_center((340, 140), (340, 140)), (316, 238))
        self.assertEqual(coarse_packet_center((320, 80), (340, 140)), (296, 178))
        self.assertEqual(station_coarse_packet(dict(u=320, v=80, line_angle_deg=-2.5),
                                               (340, 140)), '029601782A-0025')

    def test_production_sends_median_middle_ring_to_chassis(self):
        source = Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8')
        node = next(item for item in ast.parse(source).body
                    if isinstance(item, ast.FunctionDef) and item.name == 'run_station_center')
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (True, np.zeros((480, 640, 3), np.uint8))
        readings = [(320, 79), (320, 81)]
        detector = Mock(side_effect=[dict(u=x, v=y, line_angle_deg=-2.5)
                                     for x, y in readings])
        send = Mock()
        scope = dict(os=os, cv2=cv2, np=np, time=time, cap=capture, cap2=None,
                     prepare_raw_camera=Mock(), open_camera=Mock(),
                     station_view=lambda frame, fine, target: frame,
                     find_station_center=detector, send_data=send,
                     load_station_target=lambda: (340, 140),
                     coarse_packet_center=coarse_packet_center,
                     station_coarse_packet=station_coarse_packet,
                     MSG_POSITION=ord('P'), MSG_ERROR=ord('E'),
                     RecognitionError=RuntimeError)
        exec(compile(ast.Module(body=[node], type_ignores=[]), '<station>', 'exec'), scope)
        self.assertTrue(scope['run_station_center']('coarse'))
        send.assert_called_once_with('029601782A-0025', ord('P'))
        self.assertEqual(detector.call_count, 2)

    def test_fine_uses_two_stable_frames(self):
        source = Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8')
        node = next(item for item in ast.parse(source).body
                    if isinstance(item, ast.FunctionDef) and item.name == 'run_station_center')
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (True, np.zeros((1080, 1920, 3), np.uint8))
        detector = Mock(side_effect=[dict(u=x, v=y) for x, y in
                                     [(954, 518), (956, 520)]])
        send = Mock()
        scope = dict(os=os, cv2=cv2, np=np, time=time, cap=capture, cap2=None,
                     prepare_raw_camera=Mock(), open_camera=Mock(),
                     station_view=lambda frame, fine, target: frame,
                     find_station_center=detector, send_data=send,
                     load_station_target=lambda: (340, 140),
                     coarse_packet_center=coarse_packet_center,
                     station_coarse_packet=station_coarse_packet,
                     MSG_POSITION=ord('P'), MSG_ERROR=ord('E'),
                     RecognitionError=RuntimeError)
        exec(compile(ast.Module(body=[node], type_ignores=[]), '<station>', 'exec'), scope)
        self.assertTrue(scope['run_station_center']('fine'))
        send.assert_called_once_with('095505192', ord('P'))
        self.assertEqual(detector.call_count, 2)


if __name__ == '__main__':
    unittest.main()
