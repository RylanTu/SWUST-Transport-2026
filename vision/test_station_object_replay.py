"""实拍遮挡回归：缺少本地留档时显式跳过，不伪造测试图。"""
import json
import unittest
from pathlib import Path
import cv2
import numpy as np
from station_ring import find_station_center
from vision_targets import station_view

ROOT = Path(__file__).resolve().parents[1]

class ObjectRingReplay(unittest.TestCase):
    def test_occluded_seed_recovers_ground_center(self):
        profile = ROOT/'output/two-camera-calibration-20261029/held_station_manual_motion.json'
        archive = ROOT/'output/station-batch-worker/captures'
        if not profile.exists():
            self.skipTest('需要本地实拍标定与图像')
        cfg = json.loads(profile.read_text(encoding='utf8'))
        for key in ('83f4cffa','b2eabbf1','f78fa4c2','a874721a'):
            folders = list(archive.glob('*'+key+'*'))
            if not folders:
                self.skipTest('缺少实拍组 '+key)
            original = json.loads((folders[0]/'result.json').read_text(encoding='utf8'))
            points = []
            for i in range(5):
                frame = cv2.imread(str(folders[0]/('frame-%d.jpg'%i)))
                self.assertIsNotNone(frame)
                view = station_view(frame,True,cfg['target'],cfg['camera'])
                result = find_station_center(view,target=cfg['target'])
                self.assertIsNotNone(result)
                points.append([result['u'],result['v']])
            # 保持原正常帧的中心；不能靠把所有结果固定到目标点来通过稳定性检查。
            self.assertLess(float(np.max(np.ptp(points,axis=0))),0.1)
            np.testing.assert_allclose(points[0],original['centers'][0],atol=0.1)

if __name__ == '__main__':
    unittest.main()
