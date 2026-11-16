"""Saved black image regression; the removed fine-grasp page is outside premerge."""
"""Dim cap recovery requires independent channels and an enclosing body."""
import ast,json,unittest
from pathlib import Path
from unittest.mock import patch
import cv2,numpy as np
import recognition
import material_circle_fast as fast
from material_center_calibration import candidate_region_is_full


class BlackShadowSamples(unittest.TestCase):
    def setUp(self):
        folder=Path(__file__).with_name('testdata')/'black_shadow_20261011'
        self.frame=cv2.imread(str(folder/'20260930-092739-098856.jpg'))
        config=json.loads((folder/'colors.json').read_text(encoding='utf-8-sig'))
        self.config=patch.object(recognition.COLOR_CALIBRATION,'saved',config)
        self.config.start()
        self.addCleanup(self.config.stop)

    def test_top_is_found_instead_of_shadow_or_larger_body(self):
        rows=fast.target_circles(self.frame,'5',recognition.material_top_circles,
                                 recognition.color_mask,36)
        self.assertEqual(len(rows),1)
        self.assertLess(np.hypot(rows[0]['u']-324,rows[0]['v']-268),3)
        self.assertLess(abs(rows[0]['r']-36),2)
        self.assertTrue(candidate_region_is_full(self.frame,rows[0],'5',recognition.color_mask))

    def test_fast_tracking_retains_body_recovery(self):
        rows=recognition.material_top_circles(self.frame,36,True,15,'5',fast_search=True)
        self.assertEqual(len(rows),1)
        self.assertLess(np.hypot(rows[0]['u']-324,rows[0]['v']-268),3)

    def test_dim_and_soft_edges_keep_top_center(self):
        from raw_color_first import pending_circles
        samples=[(self.frame,(324,268))]
        folder=Path(__file__).with_name('testdata')/'black_weak_edge_20261011'
        samples.append((cv2.imread(str(folder/'black-14.jpg')),(376,254)))
        for original,expected in samples:
            for frame in (np.clip(original.astype(float)*.9,0,255).astype(np.uint8),
                          cv2.GaussianBlur(original,(3,3),.7)):
                previous=None;state={}
                for _ in range(3):
                    rows=pending_circles(frame,('5',),recognition.material_top_circles,
                        recognition.color_mask,36,previous,'5' if previous else None,0,state)
                    self.assertTrue(rows)
                    self.assertLess(np.hypot(rows[0]['u']-expected[0],rows[0]['v']-expected[1]),6)
                    if previous:
                        self.assertLess(np.hypot(rows[0]['u']-previous[0],rows[0]['v']-previous[1]),3)
                    previous=(rows[0]['u'],rows[0]['v'])

    def test_shadow_above_block_does_not_become_target(self):
        rows=recognition.material_top_circles(self.frame[:200],36,True,15,'5')
        self.assertEqual(rows,[])


    def test_recovery_requires_body_and_both_channels(self):
        hsv=cv2.cvtColor(self.frame,cv2.COLOR_BGR2HSV)
        _,circles,edges=fast.material_edge_candidates(self.frame,hsv,15)
        self.assertEqual(fast.recover_black_top(self.frame,hsv,36,[],edges),[])
        without_green=self.frame.copy();without_green[:,:,1]=52
        self.assertEqual(fast.recover_black_top(without_green,hsv,36,circles[0],edges),[])

    def test_successful_normal_black_search_does_not_run_recovery(self):
        folder=Path(__file__).with_name('testdata')/'black_weak_edge_20261011'
        frame=cv2.imread(str(folder/'black-12.jpg'))
        config=json.loads((folder/'colors.json').read_text())
        with patch.object(recognition.COLOR_CALIBRATION,'saved',config),patch.object(fast,'recover_black_top') as recovery:
            self.assertTrue(recognition.material_top_circles(frame,36,True,15,'5'))
            recovery.assert_not_called()


if __name__=='__main__':unittest.main()
