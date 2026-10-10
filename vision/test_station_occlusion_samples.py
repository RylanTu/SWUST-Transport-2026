"""Optional regression against authorised Jetson captures kept in local tmp.

Run with STATION_SAMPLE_DIR pointing at the extracted 38-photo archive.
These coordinates preserve verified ground-edge outputs, not world accuracy.
"""
import os
import unittest
from pathlib import Path
import cv2
from station_ring import find_station_center


class OcclusionSamples(unittest.TestCase):
    folder = Path(os.environ.get('STATION_SAMPLE_DIR',
                  str(Path(__file__).resolve().parents[1]/'tmp'/'station-occlusion')))

    def frame(self, suffix):
        paths = list(self.folder.rglob('*'+suffix+'.jpg'))
        if not paths:
            self.skipTest('local Jetson sample archive is unavailable')
        frame = cv2.imread(str(paths[0]))
        self.assertIsNotNone(frame, str(paths[0]))
        return frame

    def test_blocks_keep_exposed_ground_centres(self):
        expected = {
            '2e86398ebce44671a99cbca87e7926a1-first-raw': (340.63,142.77),
            '2e86398ebce44671a99cbca87e7926a1-last-corrected': (340.77,139.99),
            '2e86398ebce44671a99cbca87e7926a1-last-raw': (341.00,139.70),
            'abdb5ae8b1114b81add3af47cf7b997f-first-raw': (345.35,142.29),
            'abdb5ae8b1114b81add3af47cf7b997f-last-corrected': (340.55,143.15),
            'abdb5ae8b1114b81add3af47cf7b997f-last-raw': (340.74,142.95),
            'c460c878307f4defb69506518c1b0634-last-corrected': (345.13,142.58),
        }
        for name, (u,v) in expected.items():
            with self.subTest(image=name):
                result = find_station_center(self.frame(name))
                self.assertIsNotNone(result)
                self.assertNotIn('kind',result)
                self.assertEqual(len(result['circles']),3)
                self.assertAlmostEqual(result['u'],u,delta=1)
                self.assertAlmostEqual(result['v'],v,delta=1)

    def test_native_fine_centres_with_blocks(self):
        expected = {
            '2e86398ebce44671a99cbca87e7926a1-last-fine': (958.49,518.88),
            'abdb5ae8b1114b81add3af47cf7b997f-last-fine': (957.23,534.75),
            'c460c878307f4defb69506518c1b0634-last-fine': (981.12,531.68),
        }
        for name,(u,v) in expected.items():
            with self.subTest(image=name):
                result = find_station_center(self.frame(name),fine=True)
                self.assertIsNotNone(result)
                self.assertAlmostEqual(result['u'],u,delta=2)
                self.assertAlmostEqual(result['v'],v,delta=2)

    def test_tray_and_empty_road_do_not_become_ground_triples(self):
        for name in ('d35f77d6fa5e4d39ae8f0ed9917bd4d5',
                     'e152e5a766de4ba3a28b5bf3c94629f0',
                     '7b99389a0d7e4edd9d4fde0ea4f53125',
                     'bf943502c8c44470b6d507eca69d6980'):
            with self.subTest(image=name):
                frame = self.frame(name)
                self.assertIsNone(find_station_center(frame,fine=frame.shape[:2]==(1080,1920)))


if __name__ == '__main__':
    unittest.main()
