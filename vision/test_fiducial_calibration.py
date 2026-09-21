import unittest
import cv2
import numpy as np
import fiducial_calibration as f


class FiducialCalibrationTests(unittest.TestCase):
    def test_codes_decode_in_every_rotation(self):
        for tag_id in list(range(12))+[32,63]:
            marker=f.marker_matrix(tag_id)
            for rotation in range(4):
                decoded=f.decode_matrix(np.rot90(marker,-rotation))
                self.assertIsNotNone(decoded)
                self.assertEqual(decoded[0],tag_id)

    def test_synthetic_board_detects_all_ids(self):
        image=np.full((520,700),255,np.uint8)
        for tag_id in range(12):
            row,col=tag_id//4,tag_id%4
            marker=cv2.resize((1-f.marker_matrix(tag_id))*255,(120,120),interpolation=cv2.INTER_NEAREST)
            y,x=40+row*155,40+col*155
            image[y:y+120,x:x+120]=marker
        tags=f.detect(cv2.cvtColor(image,cv2.COLOR_GRAY2BGR))
        self.assertEqual([tag['id'] for tag in tags],list(range(12)))

    def test_low_contrast_shadowed_board_detects_all_ids(self):
        image=np.full((520,700),155,np.uint8)
        for tag_id in range(12):
            row,col=tag_id//4,tag_id%4
            marker=cv2.resize(f.marker_matrix(tag_id),(120,120),interpolation=cv2.INTER_NEAREST)
            marker=np.where(marker==1,55,120).astype(np.uint8)
            y,x=40+row*155,40+col*155
            image[y:y+120,x:x+120]=marker
        tags=f.detect(cv2.cvtColor(image,cv2.COLOR_GRAY2BGR))
        self.assertEqual([tag['id'] for tag in tags],list(range(12)))

    def test_gripper_fit_recovers_geometry(self):
        samples=[]
        pivot=np.array([12.0,35.0]);offset=80.0;per_push=1.2
        center=181.5;sign=-1
        for push,yaw in [(-20,160),(0,170),(20,180),(40,190),(60,200),(10,165),(50,195)]:
            angle=np.radians(sign*(yaw-center));radius=offset+per_push*push
            xy=pivot+radius*np.array([np.sin(angle),np.cos(angle)])
            samples.append(dict(push_mm=push,yaw_deg=yaw,x_mm=xy[0],y_mm=xy[1]))
        result=f.fit_arm_xy(samples)
        self.assertAlmostEqual(result['pivot_x_mm'],pivot[0],delta=.2)
        self.assertAlmostEqual(result['pivot_y_mm'],pivot[1],delta=.2)
        self.assertAlmostEqual(result['reach_per_push'],per_push,delta=.01)
        self.assertEqual(result['yaw_sign'],sign)

    def test_lift_fit_recovers_height_relation(self):
        result=f.fit_lift([dict(lift_mm=5,contact_height_mm=90),
                           dict(lift_mm=47,contact_height_mm=50)])
        self.assertAlmostEqual(result['lift_zero_height_mm'],94.76190476,delta=.001)
        self.assertAlmostEqual(result['lift_per_mm'],1.05,delta=.001)


if __name__=='__main__': unittest.main()
