"""Confirmed same-frame circle labels must not move production on weak evidence."""
import unittest

from material_center_calibration import match_center, center_bias, select_top_candidate


class MaterialCenterTests(unittest.TestCase):
    def test_stronger_radial_base_does_not_replace_elevated_top(self):
        # Candidate values from capture 20260930-092315-496b2c.
        base=dict(u=125.5,v=212.5,r=45.9,color='1',quality=.681)
        top=dict(u=59.5,v=205.5,r=32.5,color='1',quality=.625)
        config=dict(ground_h=[[1,0,-343.4],[0,1,-228.7],[0,0,1]],
                    camera_x_mm=0,camera_y_mm=0)
        self.assertIs(select_top_candidate([base,top],config),top)
        # An adjacent object sideways to the projection ray must not win.
        sideways=dict(top,u=59.5,v=260,quality=.68)
        self.assertIs(select_top_candidate([base,top,sideways],config),top)

    def test_negative_arc_quality_keeps_detected_seed(self):
        config=dict(ground_h=[[1,0,0],[0,1,0],[0,0,1]],
                    camera_x_mm=0,camera_y_mm=0)
        for quality in (-.1,0):
            with self.subTest(quality=quality):
                seed=dict(u=200,v=200,r=36,color='1',quality=quality,
                          partial=True)
                self.assertIs(select_top_candidate([seed],config),seed)

    def test_negative_quality_does_not_admit_unrelated_or_weak_circle(self):
        config=dict(ground_h=[[1,0,0],[0,1,0],[0,0,1]],
                    camera_x_mm=0,camera_y_mm=0)
        seed=dict(u=200,v=200,r=36,color='1',quality=-.1,partial=True)
        weak=dict(seed,u=220,v=220,quality=-.5)
        other_color=dict(seed,u=225,v=225,color='3',quality=-.11)
        self.assertIs(select_top_candidate([seed,weak,other_color],config),seed)

    def test_same_frame_match_and_miss(self):
        rows=[dict(u=100.0,v=80.0,color='2')]
        hit=match_center(rows,103,82,'2')
        self.assertEqual(hit['status'],'matched')
        self.assertAlmostEqual(hit['auto_u'],100)
        self.assertEqual(match_center(rows,103,82,'1')['status'],'wrong_color')
        self.assertEqual(match_center(rows,200,200,'2')['status'],'missed')

    def test_unselected_colour_uses_nearest_circle_and_reports_it(self):
        rows=[dict(u=100.0,v=80.0,color='2'),
              dict(u=150.0,v=80.0,color='4')]
        hit=match_center(rows,148,81)
        self.assertEqual(hit['status'],'matched')
        self.assertEqual(hit['detected_color'],'4')
        self.assertEqual(match_center(rows,300,300)['detected_color'],None)

    def test_bias_requires_three_nearby_consistent_hits_of_same_color(self):
        samples=[dict(status='matched',color='2',auto_u=u,auto_v=80,
                      manual_u=u+2,manual_v=79) for u in (90,110,130)]
        config={'material_center_samples':samples}
        self.assertEqual(center_bias(config,'2',110,80),(2.0,-1.0))
        self.assertEqual(center_bias(config,'1',110,80),(0.0,0.0))
        self.assertEqual(center_bias(config,'2',500,400),(0.0,0.0))
        config['material_center_samples']=samples[:2]
        self.assertEqual(center_bias(config,'2',110,80),(0.0,0.0))

    def test_inconsistent_or_large_bias_is_not_applied(self):
        config={'material_center_samples':[dict(status='matched',color='1',auto_u=100+i,
                 auto_v=80,manual_u=100+i+20,manual_v=80) for i in range(3)]}
        self.assertEqual(center_bias(config,'1',101,80),(0.0,0.0))
        for index,row in enumerate(config['material_center_samples']):
            row['manual_u']=row['auto_u']+(-7 if index==0 else 7 if index==1 else 0)
        self.assertEqual(center_bias(config,'1',101,80),(0.0,0.0))


if __name__=='__main__': unittest.main()
