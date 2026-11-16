"""总览提示只引导高位搜索，绝不作为下抓圆心。"""
import unittest
from unittest.mock import Mock,patch
import numpy as np
from dynamic_pick_service import overview_observation
from test_indexed_stop_pick import controller


class OverviewColorPriority(unittest.TestCase):
    def observe(self,color='5'):
        x=controller(True)
        detector=Mock(return_value=[])
        return x,detector,(np.zeros((480,640,3),np.uint8),x.g,x.overview_pose,
            dict(color=color,top_z_mm=100),{'4':{},'5':{},'6':{}},x,detector)

    def test_color_precedes_circle_and_is_not_a_precision_candidate(self):
        x,detect,args=self.observe()
        with patch('dynamic_pick_service.center_color_hint',return_value=x.centers[0]):
            points,hint,source=overview_observation(*args)
        self.assertEqual(points,[])
        np.testing.assert_equal(hint,x.centers[0])
        self.assertEqual(source,'color_region');detect.assert_not_called()

    def test_black_remaining_slot_is_only_a_hint(self):
        x,detect,args=self.observe()
        with patch('dynamic_pick_service.center_color_hint',return_value=None),patch(
                'dynamic_pick_service.coarse_color_stops',return_value={'5':[x.centers[2]]}) as coarse:
            points,hint,source=overview_observation(*args)
        self.assertEqual(points,[]);self.assertEqual(source,'remaining_stop_hypothesis')
        self.assertNotIn('5',coarse.call_args[0][3]);detect.assert_not_called()

    def test_no_hint_falls_back_to_circle(self):
        x,detect,args=self.observe('4')
        with patch('dynamic_pick_service.center_color_hint',return_value=None):
            overview_observation(*args)
        detect.assert_called_once()

    def test_missing_target_repeats_high_probe_rounds_without_gripping(self):
        x=controller(True);x.center_only=x.direct_grasp=x.full_travel=True
        pose=x.overview_pose.copy();material=dict(grasp_z_mm=100)
        rounds=0;previous_count=0
        for i in range(400):
            stamp=1+i*.05
            result=x.step(pose,stamp,[],stamp,material)
            if result is not None:
                action,pose=result
                self.assertIn(action,(1,7))
                self.assertAlmostEqual(pose[1],x.safe)
            self.assertIsNone(x.tracking_point)
            self.assertFalse(x.direct_descent_active)
            self.assertLessEqual(len(x.center_probes),3)
            if previous_count and not x.center_probes:rounds+=1
            previous_count=len(x.center_probes)
        self.assertGreaterEqual(rounds,2)

    def test_single_or_stale_hint_cannot_probe(self):
        x=controller(True);x.center_only=True;q=x.overview_pose.copy()
        for stamp in (1.,1.,1.5):
            x.step(q,stamp,[],stamp,dict(grasp_z_mm=100),overview_hint=x.centers[0])
            self.assertIsNone(x.center_probe_goal)


if __name__=='__main__':unittest.main()
