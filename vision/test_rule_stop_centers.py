"""规则几何离线测试；名义观察点不冒充实测夹持位置。"""
import unittest
import numpy as np
from indexed_stop_pick import rule_stop_centers, IndexedStopPick


class RuleCentersTests(unittest.TestCase):
    def test_near_one_and_equal_spacing(self):
        center=np.array([222.62275120270732,0.])
        p=rule_stop_centers(dict(center_xy_mm=center))
        np.testing.assert_allclose(p,[[122.6227512,0],[272.6227512,-86.60254038],
                                      [272.6227512,86.60254038]],atol=1e-7)
        np.testing.assert_allclose(np.linalg.norm(p-center,axis=1),100)
        np.testing.assert_allclose(np.linalg.norm(p-np.roll(p,1,axis=0),axis=1),100*np.sqrt(3))

    def test_shift_and_phase(self):
        p=rule_stop_centers(dict(center_xy_mm=[200,20],near_direction_deg=0))
        np.testing.assert_allclose(p[0],[300,20])
        np.testing.assert_allclose(p.mean(axis=0),[200,20])

    def test_formal_cannot_use_nominal_even_if_flagged(self):
        with self.assertRaises(ValueError):
            IndexedStopPick(dict(rule_layout=dict(center_xy_mm=[222,0]),validated=True),None,None)

    def test_invalid_position(self):
        with self.assertRaises(ValueError):rule_stop_centers(dict(center_xy_mm=[float('nan'),0]))


if __name__=='__main__':unittest.main()
