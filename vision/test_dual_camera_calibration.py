import tempfile
import unittest
import time
from pathlib import Path
import cv2
import numpy as np
from dual_camera_model import CalibrationModel,points,grip_feature
from dual_camera_agent import Agent
from dual_camera_web import Panel


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.model=CalibrationModel(Path(self.temp.name)/'cal.json')
    def tearDown(self):self.temp.cleanup()
    def test_held_out_points_not_used_for_fit(self):
        p=self.model.profile('station')
        for q in points(40):p['points'][q['id']]=dict(q,u=960+2*q['x']+.2*q['y'],v=540+.1*q['x']-2*q['y'])
        r=self.model.fit_plane('station');self.assertTrue(r['validated'])
        h=np.array(r['homography'])
        p['points']['V02']['u']+=10
        r=self.model.fit_plane('station');self.assertFalse(r['validated'])
        np.testing.assert_allclose(h,r['homography'])
        self.assertGreater(max(v['error_mm'] for v in r['validation']),2)
    def test_each_camera_uses_its_own_lens_and_data(self):
        p=self.model.profile('station');rng=np.random.RandomState(7)
        obj=np.zeros((54,3),np.float32);obj[:,:2]=np.mgrid[:9,:6].T.reshape(-1,2)*20
        k=np.array([[1300.,0,960],[0,1290,540],[0,0,1]])
        for i in range(18):
            corners,_=cv2.projectPoints(obj,rng.uniform(-.45,.45,3),np.array([rng.uniform(-90,20),rng.uniform(-60,20),rng.uniform(350,650)]),k,np.zeros(5))
            p['samples'].append((corners.reshape(-1,2)+rng.normal(0,.03,(54,2))).tolist())
        p['reference']={'old':True};r=self.model.fit_lens('station')
        self.assertLess(r['rms'],.15);self.assertIsNone(p['reference'])
        self.assertIsNone(self.model.profile('gripper')['lens'])
    def test_plane_requires_training_points(self):
        with self.assertRaises(ValueError):self.model.fit_plane('station')
    def test_gain_preserves_units_sign_and_height(self):
        p=self.model.profile('gripper');p['lens']={'ok':True}
        before=dict(feature=dict(u=500.,v=400.),pose={},height_mm=20,region='middle',space='undistorted_native')
        p['base']=before
        after=dict(before,feature=dict(u=510.,v=398.))
        r=self.model.gain('gripper',after,'push',5);self.assertFalse(r['complete'])
        np.testing.assert_allclose(p['gains']['middle']['push']['column'],[2,-.4])
        p['base']=before
        with self.assertRaises(ValueError):self.model.gain('gripper',dict(after,height_mm=21),'yaw',2)
    def test_target_top_circle_comes_from_image(self):
        im=np.full((1080,1920,3),210,np.uint8);cv2.circle(im,(950,500),90,(0,0,220),-1)
        r=grip_feature(im,'1',(940,505));self.assertIsNotNone(r)
        self.assertAlmostEqual(r['u'],950,delta=.5);self.assertAlmostEqual(r['v'],500,delta=.5)
        self.assertIsNone(grip_feature(np.full_like(im,210),'1'))
    def test_board_dimensions_do_not_silently_change_samples(self):
        self.model.profile('station')['samples']=[[[1,2]]]
        with self.assertRaises(ValueError):self.model.paper('station',10,40)


class FakeAgent(Agent):
    def __init__(self,version='DUAL CAM V1'):
        super().__init__();self.version=version;self.calls=[]
    def exchange(self,op,value,timeout=25):
        self.calls.append((op,value))
        if op=='Q':return self.version
        if op=='V':return 'P+040L000Y180' if value==0 else 'T+0400A1800'
        if op=='I':return 'Y+0000'
        return 'DONE'


class AgentTests(unittest.TestCase):
    def test_serial_acknowledgement_ignores_old_sequence(self):
        def packet(payload):
            data=payload.encode().ljust(15,b'\0');check=ord('G')
            for b in data:check^=b
            return bytes([255,ord('G')])+data+bytes([check,254])
        class Port:
            def __init__(self):self.data=packet('00DONE')+packet('01DONE');self.sent=[]
            def reset_input_buffer(self):pass
            def write(self,b):self.sent.append(b)
            def flush(self):pass
            def read(self,n):d=self.data[:n];self.data=self.data[n:];return d
        a=Agent();a.port=Port();self.assertEqual(a.exchange('X',10),'DONE')
        self.assertEqual(len(a.port.sent),1);self.assertEqual(a.port.sent[0][2:9],b'01X+010')

    def test_timed_out_motion_is_not_retried(self):
        class Port:
            def __init__(self):self.sent=[]
            def reset_input_buffer(self):pass
            def write(self,b):self.sent.append(b)
            def flush(self):pass
            def read(self,n):time.sleep(.002);return b''
        a=Agent();a.port=Port()
        with self.assertRaises(ValueError):a.exchange('X',10,timeout=.01)
        self.assertTrue(a.uncertain);self.assertEqual(len(a.port.sent),1)
        a=Agent();a.port=Port()
        with self.assertRaises(ValueError):a.exchange('Q',0,timeout=.01)
        self.assertFalse(a.uncertain)

    def test_normal_firmware_cannot_move(self):
        a=FakeAgent('RAW GRAB V7')
        with self.assertRaises(ValueError):a.motion('forward',10,True)
        self.assertEqual(a.calls,[('Q',0)])
    def test_query_has_no_motion(self):
        a=FakeAgent();self.assertTrue(a.motion('query')['ready'])
        self.assertTrue(all(op in 'QVI' for op,v in a.calls))
    def test_small_steps_and_unknown_state_are_enforced(self):
        a=FakeAgent()
        for action,value in [('forward',21),('push',6),('lift',20),('chassis_yaw',6)]:
            with self.assertRaises(ValueError):a.motion(action,value,True)
        self.assertTrue(all(op in 'QVI' for op,v in a.calls))
        a.motion('push',.5,True);self.assertIn(('f',5),a.calls)
        a.uncertain=True;a.calls=[]
        with self.assertRaises(ValueError):a.motion('forward',10,True)
        self.assertTrue(all(op in 'QVI' for op,v in a.calls))


class WebWorkflowTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.panel=Panel('http://127.0.0.1:1','test',Path(self.temp.name)/'cal.json')
    def tearDown(self):self.temp.cleanup()
    def test_full_point_workflow_and_stale_freeze_rejection(self):
        p=self.panel.model.profile('station');p['lens']={'rms':0.1}
        frame=np.full((1080,1920,3),230,np.uint8)
        for q in points(40):cv2.circle(frame,(960+q['x']*2,540-q['y']*2),5,(0,0,0),-1)
        self.panel.frozen['station']=dict(id='frame1',frame=frame,space='undistorted_native',meta={})
        for q in points(40):
            self.panel.execute('point',dict(camera='station',frame_id='frame1',point=q['id'],u=960+q['x']*2+.5,v=540-q['y']*2+.3))
        r=self.panel.execute('plane_fit',dict(camera='station'));self.assertTrue(r['validated'])
        with self.assertRaises(ValueError):self.panel.execute('point',dict(camera='station',frame_id='old',point='T01',u=800,v=460))
        self.panel.execute('export',dict(camera='station'))
        d=__import__('json').loads((Path(self.temp.name)/'dual_camera_parameters.json').read_text(encoding='utf8'))
        self.assertFalse(d['profiles']['station']['ready_for_integration'])
        self.assertFalse(d['profiles']['gripper']['ready_for_integration'])
    def test_suggestion_is_signed_and_does_not_move(self):
        p=self.panel.model.profile('gripper')
        from test_calibration_runtime import profile
        import copy
        p.update(profile())
        p['reference']['feature']=dict(u=400,v=300)
        obs=copy.deepcopy(p['reference']);obs['feature']=dict(u=410,v=294)
        self.panel.observe=lambda *args:obs
        self.panel.remote=lambda *args: self.fail('Suggested correction must not transmit motor requests')
        r=self.panel.execute('suggest',dict(camera='gripper'))
        self.assertFalse(r['motion_sent']);self.assertAlmostEqual(r['suggested']['push'],-5);self.assertAlmostEqual(r['suggested']['yaw'],2)
    def test_new_reference_invalidates_physical_approval_and_export(self):
        p=self.panel.model.profile('station');p['validations']=[dict(success=True)]
        exported=Path(self.temp.name)/'dual_camera_parameters.json';exported.write_text('{}')
        self.panel.model.reference('station',dict(height_mm=0,feature=dict(u=900,v=500)))
        self.assertEqual(p['validations'],[]);self.assertFalse(exported.exists())


if __name__=='__main__':unittest.main()
