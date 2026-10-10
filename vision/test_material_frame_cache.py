import ast
import unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import numpy as np
import recognition
from material_center_calibration import candidate_region_is_full

class MaterialFrameCacheTests(unittest.TestCase):
    def test_cached_checks_match_uncached_checks_and_label_once_per_colour(self):
        frame=np.full((240,320,3),180,np.uint8)
        cv2.circle(frame,(100,120),36,(0,0,220),-1)
        cv2.circle(frame,(220,120),36,(200,0,0),-1)
        rows=[dict(u=100,v=120,r=36,coverage=1),dict(u=101,v=120,r=36,coverage=1),
              dict(u=220,v=120,r=36,coverage=1)]
        colours=('1','1','3')
        expected=[candidate_region_is_full(frame,row,c,recognition.color_mask) for row,c in zip(rows,colours)]
        cache={}
        with patch.object(cv2,'cvtColor',wraps=cv2.cvtColor) as convert, \
             patch.object(cv2,'connectedComponentsWithStats',wraps=cv2.connectedComponentsWithStats) as labels:
            actual=[candidate_region_is_full(frame,row,c,recognition.color_mask,cache) for row,c in zip(rows,colours)]
            self.assertEqual(actual,expected)
            self.assertEqual(convert.call_count,1)
            self.assertEqual(labels.call_count,2)
        empty=np.full_like(frame,180)
        self.assertFalse(candidate_region_is_full(empty,rows[0],'1',recognition.color_mask,{}))

    def test_production_and_offline_detector_remain_identical(self):
        def detector(name):
            tree=ast.parse(Path(__file__).with_name(name).read_text(encoding='utf-8'))
            return ast.dump(next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='material_top_circles'))
        self.assertEqual(detector('recognition.py'),detector('SWUST2026.py'))

if __name__=='__main__':unittest.main()
