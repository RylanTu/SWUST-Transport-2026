"""局部映射离线回归：像素符号、耦合、验收与三圆数据隔离。"""
import copy
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
import gripper_local_calibration as local
from test_motion_calibration import fixture

class LocalTests(unittest.TestCase):
    def group(self):
        ref=dict(pose=[50,20,180],uv=[500,400],pixel_to_board=[[.2,0,0],[0,.2,0],[0,0,1]])
        j=np.array([[-3,8],[1,5.]])
        rows=[]
        for i,q in enumerate(([10,0],[-10,0],[0,2],[0,-2],[5,1],[-5,-1])):
            rows.append(dict(pose=[50+q[0],20,180+q[1]],uv=(np.array(ref['uv'])+j@q).tolist(),validation=i>=4))
        return dict(reference=ref,samples=rows)
    def test_coupled_matrix_and_correction_sign(self):
        r=local.fit(self.group());self.assertTrue(r['passed'])
        np.testing.assert_allclose(np.array(r['correction_joint_per_px'])@[-22,15],[-10,-1],atol=1e-10)
    def test_bad_validation_not_accepted(self):
        g=self.group();g['samples'][-1]['uv'][0]+=20
        self.assertFalse(local.fit(g)['passed'])
    def test_missing_direction_rejected(self):
        g=self.group();g['samples'][1]=copy.deepcopy(g['samples'][0])
        with self.assertRaises(ValueError):local.fit(g)
    def plane_group(self):
        h=np.array([[.2,.01,-20],[.03,.21,-10],[.00002,.00001,1.]])
        pixels=[[100,100],[600,100],[600,500],[100,500],[350,100],[350,500],[250,200],[450,400]]
        return dict(center_uv=[350,300],base=dict(pose=[50,20,180]),points=[dict(uv=p,xy_mm=local.project(h,p).tolist(),validation=i>=6) for i,p in enumerate(pixels)])
    def test_tilted_dot_grid_and_wrong_coordinate(self):
        g=self.plane_group();self.assertTrue(local.fit_plane(g)['passed'])
        g['points'][-1]['xy_mm'][0]+=10
        self.assertFalse(local.fit_plane(g)['passed'])
    def test_collinear_and_extrapolated_center_rejected(self):
        g=self.plane_group();g['center_uv']=[800,700]
        with self.assertRaises(ValueError):local.fit_plane(g)
        for i,r in enumerate(g['points']):r['uv']=[i*10,100]
        with self.assertRaises(ValueError):local.fit_plane(g)
    def test_record_preserves_data_and_rejects_stale_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            m,_=fixture(tmp);before=copy.deepcopy(m.data)
            pose=dict(ready=True,uncertain=False,imu_yaw_deg=0,push_mm=50,lift_mm=20,yaw_deg=180)
            panel=SimpleNamespace(advanced=m,motion=Mock(side_effect=lambda *a:dict(pose)),advanced_image=None)
            meta=copy.deepcopy(m.lenses.profile('gripper')['device_binding']);meta.update(epoch='a',sequence=1)
            data=dict(group='近侧-高位',confirmed=True)
            with patch('motion_calibration_panel.frame',side_effect=lambda *a:(np.zeros((1080,1920,3),np.uint8),dict(meta))):
                result=local.execute(panel,'freeze',data)
                data.update(frame_id=result['local_frame_id'],uv=[350,300])
                local.execute(panel,'center',data)
                point=dict(data,uv=[100,100],xy_mm=[0,0])
                local.execute(panel,'point',point)
                with self.assertRaisesRegex(ValueError,'重复点'):local.execute(panel,'point',point)
                with self.assertRaisesRegex(ValueError,'失效'):local.execute(panel,'point',dict(point,frame_id='old'))
                local.execute(panel,'undo',dict(data))
                self.assertEqual(len(local.load(m)['groups']['近侧-高位']['points']),0)
                pose['lift_mm']=21;meta['sequence']=2
                with self.assertRaisesRegex(ValueError,'高度改变'):local.execute(panel,'freeze',data)
                pose['lift_mm']=20;pose['push_mm']=60
                result=local.execute(panel,'freeze',data)
                with self.assertRaisesRegex(ValueError,'第一张'):local.execute(panel,'point',dict(point,frame_id=result['local_frame_id']))
            self.assertEqual(m.data,before)
            for call in panel.motion.call_args_list:self.assertEqual(call.args,('query',0,False))

if __name__=='__main__':unittest.main()
