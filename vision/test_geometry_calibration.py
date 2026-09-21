import unittest
import numpy as np
from geometry_calibration import fit_motion, correction


class GeometryCalibrationTests(unittest.TestCase):
    def samples(self, jacobian):
        commands = np.array([[10,0],[-10,0],[0,10],[0,-10],[10,10],[-10,-10]], dtype=float)
        before = np.tile([320.,200.], (6,1))
        return np.column_stack([commands, before, before + commands @ jacobian.T])

    def test_axis_exchange_and_sign_are_measured(self):
        jacobian = np.array([[0.15,-2.5],[3.0,0.2]])
        fitted = fit_motion(self.samples(jacobian), [322,165], 'test-profile')
        np.testing.assert_allclose(fitted['pixels_per_command_mm'], jacobian)
        observed = np.array([400.,230.])
        movement = correction(fitted, observed, 'test-profile')
        np.testing.assert_allclose(observed + jacobian @ movement, [322,165])

    def test_camera_change_is_rejected(self):
        fitted = fit_motion(self.samples(np.eye(2)), [322,165], 'original')
        with self.assertRaises(ValueError):
            correction(fitted, [400,230], 'different-crop')

    def test_same_axis_response_is_rejected(self):
        with self.assertRaises(ValueError):
            fit_motion(self.samples(np.ones((2,2))), [322,165], 'profile')

    def test_changed_target_or_bad_motion_is_rejected(self):
        samples = self.samples(np.eye(2))
        samples[0,4] += 30
        with self.assertRaises(ValueError):
            fit_motion(samples, [322,165], 'profile')


if __name__ == '__main__':
    unittest.main()
