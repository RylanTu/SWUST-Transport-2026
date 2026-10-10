import unittest
from unittest.mock import patch
import numpy as np
import station_ring as ring

class JointStationTests(unittest.TestCase):
    def setUp(self):
        self.full=np.zeros((2464,3264,3),np.uint8)
        self.fine=np.zeros((1080,1920,3),np.uint8)
        self.line=dict(u=340,v=140,r=60,line_angle_deg=.7,circles=[(140,140,50),(340,140,50),(540,140,50)])
    def test_same_capture_centre_and_line(self):
        with patch.object(ring,'find_station_center',side_effect=[self.line,dict(u=955,v=519)]) as find:
            result=ring.station_joint_center(self.full,self.fine)
        self.assertIs(find.call_args_list[0][0][0],self.full)
        self.assertFalse(find.call_args_list[0][1]['native_refine'])
        self.assertIs(find.call_args_list[1][0][0],self.fine)
        self.assertEqual(find.call_args_list[1][1]['previous'],(955,519))
        self.assertTrue(find.call_args_list[1][1]['local_only'])
        self.assertEqual(ring.station_fine_packet(result),'095505192A+0007')
        self.assertEqual(len(ring.station_fine_packet(result)),15)
    def test_missing_three_rings_never_reports_an_angle(self):
        with patch.object(ring,'find_station_center',return_value=dict(kind='search',u=320,v=0)):
            self.assertIsNone(ring.station_joint_center(self.full,self.fine))
    def test_fine_centre_must_match_middle_ring(self):
        with patch.object(ring,'find_station_center',side_effect=[self.line,dict(u=1100,v=519)]):
            self.assertIsNone(ring.station_joint_center(self.full,self.fine))

    def test_native_middle_failure_never_returns_small_image_position(self):
        with patch.object(ring,'find_station_center',side_effect=[self.line,None]):
            self.assertIsNone(ring.station_joint_center(self.full,self.fine))

    def test_real_native_middle_remains_subpixel_with_directional_shadow(self):
        import cv2
        frame=np.full((2464,3264,3),160,np.uint8)
        middle=None
        for x in (140,340,540):
            u=(x-2+.5)*3264/636-.5;v=140.5*2464/480-.5
            if x==340:middle=(u,v)
            for radius in (180,248,308):
                cv2.circle(frame,(round(u*16),round(v*16)),radius*16,(55,55,55),7,
                           lineType=cv2.LINE_AA,shift=4)
        frame[:,1650:1800]=(frame[:,1650:1800].astype(float)*.6).astype(np.uint8)
        crop=ring.fine_station_crop(frame)
        result=ring.station_joint_center(frame,crop)
        self.assertIsNotNone(result)
        left,top,_,_=ring.fine_station_roi(frame.shape)
        self.assertAlmostEqual(result['u'],middle[0]-left,delta=1)
        self.assertAlmostEqual(result['v'],middle[1]-top,delta=1)
        self.assertLess(abs(result['line_angle_deg']),.5)
    def test_distant_corner_triple_never_becomes_a_fine_move(self):
        line=dict(self.line,u=180,v=140)
        with patch.object(ring,'find_station_center',return_value=line) as find:
            self.assertIsNone(ring.station_joint_center(self.full,self.fine))
        self.assertEqual(find.call_count,1)

    def test_local_fine_search_does_not_fall_back_to_full_frame(self):
        import cv2
        with patch.object(ring.cv2,'HoughCircles',return_value=None) as search, \
             patch.object(ring,'refine_ring_center') as fit:
            self.assertIsNone(ring.find_station_center(self.fine,fine=True,
                previous=(955,519),local_only=True))
        self.assertEqual(search.call_count,2)
        self.assertLess(search.call_args[0][0].shape[0],300)
        fit.assert_not_called()

    def test_real_glare_frames_keep_previous_native_positions(self):
        import cv2
        from pathlib import Path
        for name in ('station_middle_lighting_a.jpg','station_middle_lighting_b.jpg'):
            frame=cv2.imread(str(Path(__file__).with_name('testdata')/name))
            crop=ring.fine_station_crop(frame)
            reference=ring.find_station_center(crop,fine=True)
            result=ring.station_joint_center(frame,crop)
            self.assertIsNotNone(reference)
            self.assertIsNotNone(result)
            # Compare on the same OpenCV backend, including Jetson's older build.
            self.assertAlmostEqual(result['u'],reference['u'],delta=1)
            self.assertAlmostEqual(result['v'],reference['v'],delta=1)

    def test_invalid_angle_rejected(self):
        with self.assertRaises(ValueError):ring.station_fine_packet(dict(u=955,v=519,line_angle_deg=float('nan')))
        self.assertEqual(ring.station_fine_packet(dict(u=955.1,v=519.1,line_angle_deg=-1.2)),'095505192A-0012')

if __name__=='__main__':unittest.main()
