"""离线点阵转换与真实运行几何测试，无串口、相机或网络。"""
import copy
import unittest
from unittest.mock import patch
import cv2
import numpy as np
from dot_grasp_mapping import build, digest, merge_runtime
from gripper_local_calibration import fit_plane
from dynamic_pick_service import Geometry, DynamicPickService
from test_dynamic_pick_service import calibration


class DotMappingTests(unittest.TestCase):
    def fixture(self):
        profile = dict(size=[640,480], device_binding={'device':'synthetic'},
                       lens=dict(matrix=[[500,0,320],[0,500,240],[0,0,1]],distortion=[0]*5))
        ctx = digest({k: profile.get(k) for k in ('lens','size','device_binding')})
        axes = np.array([[0,1],[-1,0]])
        rotation = np.diag([1.,-1.,-1.])
        k = np.array(profile['lens']['matrix'])
        store = dict(groups={})
        for lift in (30,40):
            points=[]
            for i,(x,y) in enumerate([(-20,-20),(20,-20),(20,20),(-20,20),(0,-20),(0,20),(-10,0),(10,0)]):
                tool=np.r_[axes@[x,y],110-150+lift]
                cam=rotation@(tool-[0,0,70])
                pixel=k@cam;pixel=pixel[:2]/pixel[2]
                points.append(dict(uv=pixel.tolist(),xy_mm=[x,y],validation=i>=6))
            group=dict(context=ctx,base=dict(pose=[None,lift,155.2]),points=points,center_uv=[320,240])
            group['report']=fit_plane(group)
            store['groups'][str(lift)]=group
        return store,profile

    def report(self):
        store,profile=self.fixture()
        return build(store,profile,paper_z_mm=110,home_grip_z_mm=150,
                     camera_above_grip_mm=70,board_to_tool=[[0,1],[-1,0]])

    def test_rigid_height_and_independent_error(self):
        r=self.report()
        self.assertTrue(r['fit_passed']);self.assertTrue(r['height_consistent'])
        self.assertLess(r['max_error_mm'],.001)
        self.assertAlmostEqual(r['tool_from_camera'][2][3],70,places=3)

    def test_unaccepted_report_cannot_drive(self):
        with self.assertRaises(ValueError):merge_runtime(calibration(),self.report())

    def test_wrong_lens_context(self):
        store,profile=self.fixture();profile['lens']['matrix'][0][0]=510
        with self.assertRaises(ValueError):build(store,profile,paper_z_mm=110,home_grip_z_mm=150,
             camera_above_grip_mm=70,board_to_tool=[[0,1],[-1,0]])

    def test_full_frame_rotating_and_descending_roundtrip(self):
        r=self.report();r['runtime_accepted']=True
        c=calibration();c['device_binding']=r['device_binding']
        c=merge_runtime(c,r);g=Geometry(c)
        for yaw in (140,180,220):
            for lift in (0,5,10):
                pose=[60,lift,yaw]
                for uv in ([0,0],[639,479],[320,240],[10,470]):
                    xyz=g.plane_point(uv,pose,140)
                    np.testing.assert_allclose(g.project(xyz,pose),uv,atol=1e-7)
                    goal=g.inverse(xyz[:2],140,yaw)
                    np.testing.assert_allclose(g.tool(goal)[:3,3],xyz,atol=1e-7)

    def test_runtime_load_uses_same_mapping(self):
        r=self.report();r['runtime_accepted']=True
        c=calibration();c['device_binding']=r['device_binding'];c['dot_grid_mapping']=r
        svc=DynamicPickService(None,None,c);svc.load()
        np.testing.assert_allclose(svc.geometry.tc,r['tool_from_camera'])

    def test_height_mismatch_rejected(self):
        r=self.report();r['runtime_accepted']=True;r['height_consistent']=False
        with self.assertRaises(ValueError):merge_runtime(calibration(),r)

    def test_height_override_only_in_explicit_trial(self):
        r=self.report();r.update(height_consistent=False,trial_height_override=True)
        c=calibration();c.update(calibration_trial=True,device_binding=r['device_binding'])
        with self.assertRaises(ValueError):merge_runtime(c,r)
        result=merge_runtime(c,r,calibration_trial=True)
        self.assertFalse(result['dot_mapping_evidence']['height_consistent'])
        self.assertFalse(result['dot_mapping_evidence']['runtime_accepted'])
        c['calibration_trial']=False
        with self.assertRaises(ValueError):merge_runtime(c,r,calibration_trial=True)

    def test_detector_outputs_base_coordinates_with_dot_geometry(self):
        from dynamic_pick_service import detect
        r=self.report();r['runtime_accepted']=True
        c=calibration();c['device_binding']=r['device_binding'];g=Geometry(merge_runtime(c,r))
        pose=[60,0,180];point=g.plane_point([350,250],pose,140)
        # 500px焦距、80mm顶面距离、15mm半径 -> 缩放后的半径36px。
        scale=36/(500*15/80)
        # OpenCV resize/remap以像素中心采样：目标图坐标=(原坐标+0.5)*scale-0.5。
        # 旧桩只乘scale，偏移恰为本次报错的0.128333mm；保持原0.001mm容差。
        with patch('material_circle_fast.target_circles',return_value=[
                dict(u=(350+.5)*scale-.5,v=(250+.5)*scale-.5)]):
            rows=detect(np.zeros((480,640,3),np.uint8),g,pose,
                        dict(color='1',top_z_mm=140,top_radius_mm=15))
        np.testing.assert_allclose(rows[0],point[:2],atol=.001)

    def test_yellow_upper_left_accepts_larger_complete_rim(self):
        from dynamic_pick_service import detect
        g = Geometry(calibration())
        pose = [60.,0.,180.]
        uv = (155,140)
        material = dict(color='2',top_z_mm=140,top_radius_mm=15)
        point = g.plane_point(uv,pose,140)[:2]
        # 实拍尺寸约为模型的1.28倍，归一化后接近46px。
        radius = round(500*15/110*1.28)
        image = np.full((480,640,3),125,np.uint8)
        yellow = cv2.cvtColor(np.uint8([[[25,200,200]]]),cv2.COLOR_HSV2BGR)[0,0]
        cv2.circle(image,uv,radius,tuple(map(int,yellow)),-1)
        rows = detect(image,g,pose,material,stop_window=(point,150.))
        self.assertEqual(len(rows),1)
        np.testing.assert_allclose(rows[0],point,atol=.35)

    def test_low_pose_recovers_large_complete_rim_for_each_color(self):
        from dynamic_pick_service import detect
        g = Geometry(calibration())
        pose = [60.,45.,180.]
        uv = (322,238)
        point = g.plane_point(uv,pose,140)[:2]
        # Radius is 1.95 times the projection at the test pose.
        radius = round(500*15/(110-45)*1.95)
        colors = [(5,200,190), (25,200,200), (120,210,190),
                  (60,210,170), (0,0,32), (95,120,185)]
        with patch('material_circle_fast.target_circles', return_value=[]), \
             patch('material_circle_fast.red_outer_rims', return_value=[]):
            for code, hsv in enumerate(colors, 1):
                with self.subTest(color=code):
                    frame = np.full((480,640,3),145,np.uint8)
                    bgr = cv2.cvtColor(np.uint8([[hsv]]),cv2.COLOR_HSV2BGR)[0,0]
                    cv2.circle(frame,uv,radius,tuple(map(int,bgr)),-1)
                    material = dict(color=str(code),top_z_mm=140,top_radius_mm=15)
                    rows = detect(frame,g,pose,material,point,stop_window=(point,150.))
                    self.assertEqual(len(rows),1)
                    np.testing.assert_allclose(rows[0],point,atol=.25)
                    lost = detect(frame,g,pose,material,point+[13.,0.],stop_window=(point,150.))
                    self.assertEqual(lost,[])
                    self.assertEqual(detect(frame,g,pose,material,stop_window=(point,150.)),[])

    def test_real_remap_landmark_preserves_dot_coordinates(self):
        """让真实去畸变/缩放处理高斯标记，再用图像质心替代圆检测。
        不预填缩放坐标，独立检验采样像素到点阵毫米的完整变换。
        """
        from dynamic_pick_service import detect
        r=self.report();r['runtime_accepted']=True
        c=calibration();c['device_binding']=r['device_binding']
        g=Geometry(merge_runtime(c,r))
        yy,xx=np.mgrid[:480,:640]
        for lift,uv in [(0,(350,250)),(10,(420,180)),(20,(250,300))]:
            pose=[60,lift,180]
            point=g.plane_point(uv,pose,140)
            gray=np.exp(-((xx-uv[0])**2+(yy-uv[1])**2)/(2*10.**2)).astype(np.float32)
            image=np.repeat(gray[:,:,None],3,axis=2)
            def landmark(frame,*args,**kwargs):
                plane=frame[:,:,0].astype(float)
                y,x=np.mgrid[:plane.shape[0],:plane.shape[1]]
                return [dict(u=float((x*plane).sum()/plane.sum()),
                             v=float((y*plane).sum()/plane.sum()))]
            with patch('material_circle_fast.target_circles',side_effect=landmark):
                rows=detect(image,g,pose,dict(color='1',top_z_mm=140,top_radius_mm=15))
            np.testing.assert_allclose(rows[0],point[:2],atol=.001)


if __name__=='__main__':unittest.main()
