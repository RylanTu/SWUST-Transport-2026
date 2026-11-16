"""预测离开画面时必须恢复颜色搜索，不能向检测器传空图。"""
import unittest
import numpy as np
from material_circle_fast import target_circles

class TrackingSearchBoundsTests(unittest.TestCase):
    def test_invalid_predictions_recover_color_region(self):
        frame=np.zeros((240,320,3),np.uint8)
        def mask(hsv,color,group):
            m=np.zeros(hsv.shape[:2],np.uint8)
            m[100:140,140:180]=255
            return m
        for previous in ((-500,120),(900,120),(160,-500),(160,900),(float('nan'),120)):
            calls=[]
            def detector(image,radius,**kwargs):
                self.assertGreater(image.size,0)
                calls.append(image.shape)
                return [dict(color='1',u=90.,v=90.)]
            rows=target_circles(frame,'1',detector,mask,36,previous)
            self.assertEqual(len(calls),1)
            self.assertEqual(len(rows),1)
            self.assertEqual((rows[0]['u'],rows[0]['v']),(160.,120.))

if __name__=='__main__': unittest.main()
