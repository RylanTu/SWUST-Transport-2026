"""Six-colour user samples: actual caps, reflected black and ground rings."""
import json
import math
import unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import numpy as np
import recognition
import station_ring

class SixColorSamples(unittest.TestCase):
    folder=Path(__file__).with_name('testdata')/'six_color_20261010'
    def frame(self,name):return cv2.imread(str(next(self.folder.glob('*'+name+'*.jpg'))))
    def detect(self,name):
        config=json.loads((self.folder/'colors.json').read_text(encoding='utf-8'))
        with patch.object(recognition.COLOR_CALIBRATION,'saved',config):
            return recognition.material_top_circles(self.frame(name),36,allow_black=True,hough_param2=15)
    def test_complete_six_colour_caps(self):
        positions={
            '093042':{'1':(546,367),'2':(543,251),'3':(435,369),'4':(315,252),'5':(314,365),'6':(431,253)},
            '093020':{'1':(414,417),'2':(422,303),'3':(304,407),'4':(200,279),'5':(182,390),'6':(312,293)},
            '092926':{'1':(410,307),'2':(445,195),'3':(301,280),'4':(215,166),'5':(188,289),'6':(334,168)},
        }
        for name,expected in positions.items():
            rows=self.detect(name)
            for code,(u,v) in expected.items():
                candidates=[r for r in rows if r['color']==code]
                self.assertTrue(candidates,(name,code))
                best=max(candidates,key=lambda r:r['quality'])
                self.assertLess(math.hypot(best['u']-u,best['v']-v),6,(name,code,best))
    def test_dark_blue_and_reflected_black(self):
        for name,code,u,v in [('093103','3',175,383),('092959','5',216,193)]:
            candidates=[r for r in self.detect(name) if r['color']==code]
            self.assertTrue(candidates,(name,code))
            best=max(candidates,key=lambda r:r['quality'])
            self.assertLess(math.hypot(best['u']-u,best['v']-v),4)
    def test_claw_occluded_green_uses_the_exposed_cap_arc(self):
        candidates=[r for r in self.detect('092959') if r['color']=='4']
        self.assertTrue(candidates)
        best=max(candidates,key=lambda r:r['quality'])
        self.assertTrue(best.get('partial'))
        from material_center_calibration import candidate_region_is_full
        self.assertTrue(candidate_region_is_full(self.frame('092959'),best,'4',recognition.color_mask))
        # Approximate centre from the visible photographed cap outline.
        self.assertLess(math.hypot(best['u']-219,best['v']-81),4)

    def test_partial_caps_keep_known_centres_for_all_six_colours(self):
        colors={'1':(0,0,220),'2':(0,220,220),'3':(200,0,0),
                '4':(0,180,0),'5':(30,30,30),'6':(210,190,0)}
        config=json.loads((self.folder/'colors.json').read_text(encoding='utf-8'))
        with patch.object(recognition.COLOR_CALIBRATION,'saved',config):
            for code,color in colors.items():
                frame=np.full((200,220,3),180,np.uint8)
                cv2.circle(frame,(110,100),36,color,-1)
                cv2.rectangle(frame,(60,55),(100,145),(140,140,140),-1)
                rows=recognition.material_top_circles(frame,36,True,15)
                candidates=[row for row in rows if row['color']==code]
                self.assertTrue(candidates,code)
                best=max(candidates,key=lambda r:r['quality'])
                self.assertLess(math.hypot(best['u']-110,best['v']-100),3,code)

    def test_fully_hidden_cap_produces_no_target(self):
        frame=np.full((200,220,3),180,np.uint8)
        self.assertEqual(recognition.material_top_circles(frame,36,True,15),[])

    def test_complete_requested_colour_skips_extra_arc_search(self):
        frame=np.full((200,220,3),180,np.uint8)
        cv2.circle(frame,(110,100),36,(0,0,220),-1)
        config=json.loads((self.folder/'colors.json').read_text(encoding='utf-8'))
        original=cv2.HoughCircles
        with patch.object(recognition.COLOR_CALIBRATION,'saved',config), \
                patch.object(cv2,'HoughCircles',wraps=original) as search:
            rows=recognition.material_top_circles(frame,36,False,15,target_color='1')
        self.assertTrue(any(row['color']=='1' for row in rows))
        self.assertEqual(search.call_count,2)  # Original gray and V searches only.

    def test_ground_shading_does_not_become_a_partial_black_cap(self):
        for name in ('093915','094007'):
            self.assertFalse(any(row['color']=='5' for row in self.detect(name)))
    def test_visible_ground_triples_keep_their_measured_line(self):
        for name in ('093915','094007'):
            result=station_ring.find_station_center(self.frame(name))
            self.assertIsNotNone(result)
            self.assertNotIn('kind',result)
            self.assertAlmostEqual(result['u'],352,delta=3)
            self.assertAlmostEqual(result['v'],177,delta=3)
            self.assertAlmostEqual(result['line_angle_deg'],-1.6,delta=.3)

if __name__=='__main__':unittest.main()
