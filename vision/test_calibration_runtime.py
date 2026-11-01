import copy
import json
import tempfile
import unittest
from pathlib import Path
import numpy as np
from calibration_runtime import REVISION, RuntimeCalibration, check_context, physical_verified
from dual_camera_web import Panel


def profile(role='gripper'):
    obs=dict(feature=dict(u=960.,v=540.,line_angle_deg=0.),pose=dict(push_mm=40.,yaw_deg=180.),
             height_mm=20.,target_height_mm=145.,region='middle',space='undistorted_native')
    axes=('push','yaw') if role=='gripper' else ('forward','lateral')
    gains={}
    for axis,column,key in zip(axes,([2,0],[0,3]),('push_mm','yaw_deg')):
        before=copy.deepcopy(obs);after=copy.deepcopy(obs)
        before['pose'][key]-=5;after['pose'][key]+=5
        gains[axis]=dict(column=column,before=before,after=after)
    p=dict(size=[1920,1080],lens=dict(matrix=[[1000,0,960],[0,1000,540],[0,0,1]],distortion=[0]*5),
           plane=dict(validated=True),plane_height_mm=145,reference=obs,gains={'middle':gains},validations=[],ready_for_integration=True,samples=[])
    for point in range(1,(9 if role=='gripper' else 5)+1):
        for repeat in (1,2):
            p['validations'].append(dict(kind='static',point_id=point,repeat=repeat,error_mm=.5,success=True,observation=copy.deepcopy(obs)))
    return p


class RuntimeTests(unittest.TestCase):
    def test_duplicate_point_cannot_replace_coverage(self):
        p=profile();self.assertTrue(physical_verified(p,'gripper'))
        p['validations']=[copy.deepcopy(p['validations'][0]) for _ in range(18)]
        self.assertFalse(physical_verified(p,'gripper'))

    def test_runtime_load_correct_and_signed_correction(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'cal.json';p=profile()
            path.write_text(json.dumps(dict(mount_revision=REVISION,profiles={'gripper':p})))
            r=RuntimeCalibration(path,'gripper');obs=copy.deepcopy(p['reference'])
            obs['feature']['u']+=10;obs['feature']['v']-=6
            self.assertEqual(r.correction(obs),dict(push=-5.,yaw=2.))
            self.assertEqual(r.correct(np.zeros((1080,1920,3),np.uint8)).shape,(1080,1920,3))
            with self.assertRaises(ValueError):r.correct(np.zeros((480,640,3),np.uint8))

    def test_height_pose_and_unknown_metadata_rejected(self):
        p=profile()
        for key,value in [('height_mm',30),('target_height_mm',0)]:
            obs=copy.deepcopy(p['reference']);obs[key]=value
            with self.assertRaises(ValueError):check_context(p,obs,'gripper')
        for key,value in [('push_mm',180),('yaw_deg',270)]:
            obs=copy.deepcopy(p['reference']);obs['pose'][key]=value
            with self.assertRaises(ValueError):check_context(p,obs,'gripper')

    def test_trial_upserts_instead_of_counting_repeats(self):
        with tempfile.TemporaryDirectory() as d:
            panel=Panel('offline','test',Path(d)/'cal.json');p=profile()
            panel.model.data['profiles']['gripper']=p;p['validations']=[]
            panel.observe=lambda *a:copy.deepcopy(p['reference'])
            for _ in range(18):panel.execute('trial',dict(camera='gripper',point_id=1,repeat=1,error_mm=.1,success=True))
            self.assertEqual(len(p['validations']),1)
            self.assertFalse(physical_verified(p,'gripper'))

    def test_forged_ready_flag_and_old_revision_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'cal.json';p=profile();p['validations']=[]
            for revision in (REVISION,'old'):
                path.write_text(json.dumps(dict(mount_revision=revision,profiles={'gripper':p})))
                with self.assertRaises(ValueError):RuntimeCalibration(path,'gripper')

    def test_nonfinite_values_never_pass(self):
        p=profile()
        for value in (float('nan'),float('inf'),-1.):
            q=copy.deepcopy(p);q['validations'][0]['error_mm']=value
            self.assertFalse(physical_verified(q,'gripper'))
        o=copy.deepcopy(p['reference']);o['height_mm']=float('nan')
        with self.assertRaises(ValueError):check_context(p,o,'gripper')
