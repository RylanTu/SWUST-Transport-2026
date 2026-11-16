import unittest
from test_indexed_stop_pick import controller

class BatchRegionTests(unittest.TestCase):
    def test_first_batch_keeps_all_three(self):
        x=controller(True);x.set_pick_batch(0)
        self.assertEqual(len(x.on_disk(x.centers)),3)

    def test_second_batch_excludes_physical_left(self):
        x=controller(True);x.set_pick_batch(1)
        self.assertEqual(x.blocked_stop,1)  # +Y is left when facing +X from the car.
        self.assertEqual(len(x.on_disk(x.centers)),2)
        self.assertNotIn(1,x.order)
        self.assertFalse(x.require_stopped_grasp)
        for i in x.order:self.assertIn(x.next_index(i),x.order)

    def test_low_target_in_forbidden_sector_retreats_vertically(self):
        x=controller(True);x.set_pick_batch(1)
        pose=x.overview_pose.copy();pose[1]=20
        action,goal=x.step(pose,1,[x.centers[1]],1,{'color':'1'})
        self.assertEqual(action,5)
        self.assertEqual(goal[0],pose[0]);self.assertEqual(goal[2],pose[2])
        self.assertLess(goal[1],pose[1])

    def test_forbidden_extra_candidate_does_not_cancel_legal_target(self):
        x=controller(True);x.set_pick_batch(1)
        x.direct_grasp=x.center_only=True;x.overview_pending=False
        pose=x.observers[0].copy();pose[1]=20
        point=x.centers[0].copy()
        x.tracking_point=point.copy();x.tracking_stamp=.98;x.locked=0
        x.filtered_point=point.copy()
        decision=x.step(pose,1.,[point,x.centers[1]],1.,{'grasp_z_mm':112.})
        self.assertIsNotNone(decision)
        self.assertNotEqual(decision[0],5)
        self.assertFalse(x.recovering)
