import unittest
import numpy as np
from ring_contact_scene import gap, first_contact, Attachment
from ring_grasp_geometry import BAND_HEIGHT


class Geometry:
    def tool(self,pose):
        t=np.eye(4);t[:3,3]=pose;return t


class ContactTests(unittest.TestCase):
    def test_open_clear_closed_intersects(self):
        t=np.eye(4);t[2,3]=52+BAND_HEIGHT/2
        self.assertGreater(gap(t,0,np.zeros(3)),0)
        self.assertLess(gap(t,1,np.zeros(3)),0)

    def test_closure_stops_before_penetration(self):
        g=Geometry();pose=np.array([0.,0.,52+BAND_HEIGHT/2]);objects=[np.zeros(3)]
        fraction,index=first_contact(g,pose,pose,0,1,objects,objects)
        self.assertLess(fraction,1)
        self.assertGreaterEqual(gap(g.tool(pose),fraction,objects[0]),-1e-7)

    def test_sweep_detects_collision_even_with_clear_endpoint(self):
        g=Geometry();a=np.array([-60.,0.,55.]);b=np.array([60.,0.,55.])
        hit=first_contact(g,a,b,1,1,[np.zeros(3)],[np.zeros(3)])
        self.assertIsNotNone(hit)
        self.assertLess(hit[0],.5)

    def test_attachment_preserves_offset_and_lifts_without_snap(self):
        t=np.eye(4);t[:3,3]=[100,20,150];center=np.array([102.,19.,90.])
        a=Attachment(t,center)
        np.testing.assert_allclose(a.center(t),center)
        t[2,3]+=15
        np.testing.assert_allclose(a.center(t),center+[0,0,15])

    def test_vertical_separation(self):
        t=np.eye(4);t[2,3]=90
        self.assertEqual(gap(t,1,np.zeros(3)),float('inf'))

    def test_attached_object_keeps_contact_during_lift(self):
        g=Geometry();pose=np.array([0.,0.,52+BAND_HEIGHT/2]);objects=[np.zeros(3)]
        fraction,_=first_contact(g,pose,pose,0,1,objects,objects)
        a=Attachment(g.tool(pose),objects[0])
        for dz in (0,1,5,15):
            t=g.tool(pose+[0,0,dz])
            self.assertAlmostEqual(gap(t,fraction,a.center(t)),0,places=6)

    def test_other_objects_keep_rotating_after_attachment(self):
        from dynamic_image_loop_sim import Scene, simulation_config
        scene=Scene(simulation_config(),6,-1)
        before=scene.objects()
        scene.attached_index=0;scene.attached_center=before[0].copy()
        scene.advance(.1,.1)
        after=scene.objects()
        np.testing.assert_allclose(after[0],before[0])
        self.assertGreater(np.linalg.norm(after[1]-before[1]),1)


if __name__=='__main__':unittest.main()
