"""图像闭环仿真基础回归；不启动任何设备。"""
import unittest
import numpy as np
import dynamic_image_loop_sim as sim


class ImageLoopTests(unittest.TestCase):
    def test_planar_rectification_uses_geometry_and_real_detector(self):
        config=sim.simulation_config();config.update(plane_rectified=True,contour_first=True)
        geometry=sim.online.Geometry(config);scene=sim.Scene(config,0)
        material=dict(config['materials']['1'],color='1')
        for pose in ([80,0,283.5],[80,40,293.5]):
            points=sim.online.detect(scene.render(pose),geometry,pose,material)
            self.assertTrue(points)
            self.assertLess(min(np.linalg.norm(p-scene.objects()[0][:2]) for p in points),1)
        self.assertEqual(sim.online.detect(np.full((960,1280,3),180,np.uint8),geometry,[80,0,283.5],material),[])
    def test_actual_lens_and_resolution(self):
        config=sim.simulation_config()
        self.assertEqual(config['image_size'],[1280,960])
        self.assertAlmostEqual(config['camera_matrix'][0][0],645.6517121930731)
        self.assertTrue(np.any(np.asarray(config['distortion'])!=0))

    def test_pose_changes_the_rendered_image(self):
        scene=sim.Scene(sim.simulation_config(),0)
        first=scene.render([80,0,283.5])
        for pose in ([100,0,283.5],[80,40,283.5],[80,0,293.5]):
            self.assertGreater(np.mean(np.abs(first.astype(float)-scene.render(pose))),1)

    def test_blank_frame_cannot_supply_ground_truth(self):
        config=sim.simulation_config();geometry=sim.online.Geometry(config)
        points=sim.online.detect(np.full((960,1280,3),180,np.uint8),geometry,[80,0,283.5],dict(config['materials']['1'],color='1'))
        self.assertEqual(points,[])

    def test_direction_and_pause(self):
        scene=sim.Scene(sim.simulation_config(),6,-1,True)
        before=scene.theta;scene.advance(.1,2)
        self.assertLess(scene.theta,before)
        before=scene.theta;scene.advance(.1,.6)
        self.assertEqual(before,scene.theta)

    def test_wire_quantization_and_corruption(self):
        port=sim.MemoryPort();frame=sim.online.packet(1,2,1,[40.24,50.16,283.54],40,60)
        port.write(frame)
        self.assertEqual(port.sent[-1][3:6],(402,502,2835))
        corrupt=bytearray(frame);corrupt[4]^=1
        with self.assertRaises(AssertionError):port.write(corrupt)

    def test_indexed_clockwise_dwell_and_restart(self):
        scene=sim.Scene(sim.simulation_config(),6,-1,'indexed')
        scene.advance(1,1)
        self.assertAlmostEqual(scene.theta,np.pi)
        scene.advance(2,3)
        self.assertAlmostEqual(scene.theta,np.pi-2*np.pi/3)
        scene.advance(1,4)
        self.assertAlmostEqual(scene.theta,np.pi-2*np.pi/3)
        scene.advance(.5,4.5)
        self.assertAlmostEqual(scene.theta,np.pi-2*np.pi/3-np.pi/6)


if __name__=='__main__':unittest.main()
