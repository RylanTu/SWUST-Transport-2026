import unittest
import numpy as np
from ring_grasp_geometry import BAND_HEIGHT, closed_contact, material_radius, half_ring_faces


class RingTests(unittest.TestCase):
    def test_cad_profile(self):
        self.assertEqual([material_radius(z) for z in (0,8,30,52,60)],[25,25,20,15,15])
        self.assertIsNone(material_radius(61))

    def test_user_confirmed_alignment_requires_contact(self):
        r=closed_contact([0,0],52+BAND_HEIGHT/2)
        self.assertAlmostEqual(r['axial_overlap_mm'],8)
        self.assertAlmostEqual(r['required_radial_relief_mm'],.3)

    def test_eccentricity_is_not_free_tolerance(self):
        self.assertAlmostEqual(closed_contact([3,4],52+BAND_HEIGHT/2)['required_radial_relief_mm'],5.3)

    def test_low_grip_contacts_cone(self):
        self.assertGreater(closed_contact([0,0],45+BAND_HEIGHT/2)['required_radial_relief_mm'],1.8)

    def test_no_overlap_not_success(self):
        self.assertIsNone(closed_contact([0,0],70)['required_radial_relief_mm'])

    def test_mesh_finite_and_actual_height(self):
        mesh=np.concatenate(half_ring_faces(1))
        self.assertTrue(np.isfinite(mesh).all())
        self.assertAlmostEqual(np.ptp(mesh[:,2]),BAND_HEIGHT)


if __name__=='__main__':unittest.main()
