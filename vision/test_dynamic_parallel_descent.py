import unittest
import numpy as np
from dynamic_parallel_descent import descent_clear


class ParallelDescentTests(unittest.TestCase):
    def setUp(self):
        self.c=dict(validated=True,open_clear_radius_mm=32,material_envelope_radius_mm=15,margin_mm=2)

    def test_can_descend_before_two_mm_alignment(self):
        self.assertTrue(descent_clear(self.c,[8,0],[0,0],.1))

    def test_future_exit_blocks_descent(self):
        self.assertFalse(descent_clear(self.c,[8,0],[100,0],.1))

    def test_outside_opening_not_allowed_even_if_approaching(self):
        self.assertFalse(descent_clear(self.c,[16,0],[-100,0],.1))

    def test_unvalidated_fails(self):
        self.c['validated']=False
        with self.assertRaises(ValueError):descent_clear(self.c,[0,0],[0,0],.1)

    def test_default_and_invalid_observation(self):
        self.assertFalse(descent_clear(None,[0,0],[0,0],.1))
        self.assertFalse(descent_clear(self.c,[np.nan,0],[0,0],.1))


if __name__=='__main__':unittest.main()
