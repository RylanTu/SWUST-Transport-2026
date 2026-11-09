"""统一标定回归：所有合成数据仅使用临时目录，不连接或移动实车。"""
import copy
import json
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
from test_motion_calibration import fixture, hand_samples, evidence, held_samples, indexed_samples
from calibration_workflow import execute, state, context, mechanical_ready
from calibration_trial import move_pose, baseline
from dual_camera_agent import Agent
from dynamic_pick_service import DynamicPickService


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.m,self.k=fixture(self.temp.name)
        self.p=dict(ready=True,uncertain=False,push_mm=40.,lift_mm=0,yaw_deg=180.,imu_yaw_deg=0.)
        self.panel=SimpleNamespace(advanced=self.m,motion=Mock(side_effect=lambda *a:dict(self.p)),remote=Mock(),lock=threading.RLock(),state={})
    def mechanical(self):
        for p,z,a in [(40,0,180),(60,20,195),(50,10,185)]:
            self.p.update(push_mm=p,lift_mm=z,yaw_deg=a)
            execute(self.panel,'mechanical_sample',dict(measured=[100+p,200-z,a-180],confirmed=True))
    def dynamic(self):
        self.mechanical();hand_samples(self.m,self.k)
        e=evidence();e['capture_trials']=[];self.m.record_evidence(e)
        indexed_samples(self.m)
    def test_mechanical_independent_measurement_and_geometry_invalidation(self):
        with self.assertRaises(ValueError): execute(self.panel,'mechanical_sample',dict(measured=[100,200,0],confirmed=True))
        self.mechanical();self.assertTrue(mechanical_ready(self.m))
        self.m.data['settings']['base_radius_mm']+=3
        self.assertFalse(mechanical_ready(self.m))
    def test_trial_config_is_not_formal_and_preserves_other_gates(self):
        self.dynamic();c=self.m.dynamic_config(trial=True)
        self.assertFalse(c['capture_validated'])
        with self.assertRaises(ValueError): DynamicPickService(None,None,c).load()
        DynamicPickService(None,None,c,calibration_trial=True).load()
        c['timing_validated']=False
        with self.assertRaises(ValueError): DynamicPickService(None,None,c,calibration_trial=True).load()
        with self.assertRaises(ValueError): self.m.dynamic_config()
    def test_trial_single_request_record_and_failure_history(self):
        self.dynamic()
        for i in range(11):
            self.panel.remote.return_value=(json.dumps(dict(trial_id=str(i),outcome='awaiting_confirmation',controller_completed=True)).encode(),{})
            execute(self.panel,'trial_start',dict(color=1,condition='moving' if i%2 else 'stopped',confirmed=True))
            execute(self.panel,'trial_result',dict(trial_id=str(i),success=i!=0,record='video-'+str(i)))
        self.assertEqual(len(state(self.m)['trials']),11)
        self.assertEqual(len(self.m.data['evidence']['capture_trials']),10)
        self.assertTrue(self.m.dynamic_config()['capture_validated'])
        self.assertEqual(self.panel.remote.call_count,11)
    def test_changed_context_or_abort_cannot_be_accepted(self):
        self.dynamic()
        state(self.m)['trials'].append(dict(context=context(self.m),condition='moving',result=dict(trial_id='x',outcome='aborted'),success=None))
        with self.assertRaises(ValueError): execute(self.panel,'trial_result',dict(trial_id='x',success=True,record='v'))
        self.m.data['settings']['yaw_zero_deg']+=1
        with self.assertRaises(ValueError): execute(self.panel,'trial_result',dict(trial_id='x',success=False,record='v'))
    def test_placements_default_unconfirmed_and_export_requires_every_slot(self):
        self.mechanical()
        with self.assertRaises(ValueError): execute(self.panel,'placement_export',{})
        for group in ('rough_flat','rough_pickup','temp_flat','temp_stack'):
            for slot in (1,2,3): execute(self.panel,'placement_save',dict(group=group,slot=slot,confirmed=True))
        for phase in ('pickup','dropoff'):
            for slot in (1,2,3): execute(self.panel,'placement_save',dict(group='tray',slot=slot,phase=phase,confirmed=True))
        result=execute(self.panel,'placement_export',{})
        self.assertIn('185.0f',result['code']);self.assertFalse(result['applied_to_firmware'])
        self.assertTrue((Path(self.temp.name)/'placement_parameters.c').exists())
    def test_save_uses_fresh_pose_not_form_values(self):
        self.mechanical();self.p['push_mm']=77.5
        execute(self.panel,'placement_save',dict(group='rough_flat',slot=1,confirmed=True,target=[12,0,0]))
        self.assertEqual(state(self.m)['placements']['rough_flat'][0]['push_mm'],77.5)
        self.panel.motion.assert_called_with('query',0,False)
    def test_held_alignment_never_commands_yaw(self):
        self.mechanical();held_samples(self.m)
        ref=self.m.data['reference'];self.p.update(yaw_deg=ref['yaw'],imu_yaw_deg=ref['imu'])
        n=iter(range(10));sample=Mock(side_effect=lambda *a:(np.zeros((2,2,3),np.uint8),dict(epoch='x',sequence=next(n))))
        centers=[np.array(ref['center'])+np.array([5.,0])]*5+[ref['center']]*5
        def detect(*a,**kw):return dict(u=centers.pop(0)[0],v=ref['center'][1],circles=[1,2,3])
        with patch('motion_calibration_panel.frame',sample),patch('station_ring.find_station_center',side_effect=detect),patch('cv2.undistort',side_effect=lambda im,*a:im):
            result=execute(self.panel,'held_align',dict(confirmed=True))
        self.assertTrue(result['aligned'])
        moves=[c.args for c in self.panel.motion.call_args_list if c.args[0]!='query']
        self.assertTrue(moves);self.assertTrue(all(c[0] in ('forward','lateral') for c in moves))
    def test_baseline_invalidates_geometric_samples(self):
        self.dynamic();self.panel.remote.return_value=(json.dumps(self.p).encode(),{})
        execute(self.panel,'baseline',dict(push=40,lift=0,confirmed=True))
        self.assertFalse(self.m.data['hand']);self.assertFalse(mechanical_ready(self.m))


class AgentTests(unittest.TestCase):
    def agent(self):
        a=Agent();a.pose=Mock(return_value=dict(ready=True,push_mm=50,lift_mm=20,yaw_deg=180));a.exchange=Mock(return_value='DONE');return a
    def test_pose_stages_preserve_grip_and_do_not_move_chassis(self):
        a=self.agent();move_pose(a,[50,20,180],True)
        self.assertEqual([c.args[0] for c in a.exchange.call_args_list],['M','E','N','E','Z','E','N','M'])
        self.assertFalse(a.serial_lock.locked())
    def test_pose_failure_abandons_remaining_commands(self):
        a=self.agent();a.exchange.side_effect=['DONE','DONE','TIMEOUT']
        with self.assertRaises(ValueError):move_pose(a,[50,20,180],True)
        self.assertEqual(a.exchange.call_count,3);self.assertTrue(a.uncertain)
        self.assertFalse(a.serial_lock.locked())
    def test_no_confirmation_or_bad_input_sends_nothing(self):
        for target,confirm in [([50,20,180],False),([float('nan'),0,180],True),([50,20,400],True)]:
            a=self.agent()
            with self.assertRaises(ValueError):move_pose(a,target,confirm)
            a.exchange.assert_not_called()
    def test_baseline_no_motion_commands_and_full_ack(self):
        a=self.agent();a.exchange.side_effect=['DUAL CAM V1','TRIAL V1','DONE','DONE','DONE']
        baseline(a,50,20,True)
        self.assertEqual([c.args[0] for c in a.exchange.call_args_list],['Q','t','h','E','b'])
        self.assertFalse(a.serial_lock.locked())
    def test_trial_completion_and_cancel_never_restart_telemetry(self):
        import calibration_trial as module
        for cancel in (False,True):
            with tempfile.TemporaryDirectory() as folder:
                a=self.agent();a.camera=Mock();a.role='gripper';a.port=Mock()
                binding=dict(device='test',card='test',size=[1920,1080])
                a.frame=Mock(return_value=(b'',binding))
                service=Mock();service.geometry.corridor.return_value=True
                def exchange(op,*args,**kw):
                    if op=='t':return 'TRIAL V1'
                    if op=='d':
                        kw['observer']('#D,1,1,1,0,40,0,180,0,0,2')
                        if cancel:a.trial_cancel.set()
                        kw['observer'](None)
                        kw['observer']('#D,1,2,1,40,40,0,180,0,0,2')
                        kw['observer']('#X,1,1')
                        return 'DONE'
                    raise AssertionError(op)
                a.exchange.side_effect=exchange
                with patch.object(module,'DynamicPickService',return_value=service),patch.object(module,'TrialCamera'),patch.object(module,'__file__',str(Path(folder)/'calibration_trial.py')):
                    result=module.run_trial(a,dict(calibration_trial=True,image_size=[1920,1080],calibration_report=dict(binding=binding)),1,True)
                self.assertEqual(result['outcome'],'cancelled' if cancel else 'awaiting_confirmation')
                self.assertEqual(service.handle.call_count,1 if cancel else 3)
                self.assertFalse(a.serial_lock.locked())
                self.assertEqual(len(list((Path(folder)/'calibration-trials').glob('*.json'))),1)

    def test_mixed_telemetry_and_binary_ack_split_reads(self):
        a=Agent();a.seq=0;seen=[]
        body=b'01DONE'.ljust(15,b'\0');ck=ord('G')
        for b in body:ck^=b
        data=b'#D,1,2,1,100,40,0,180,0,0,2\n#X,1,1\n'+b'\xffG'+body+bytes([ck,254])
        a.port=Mock();a.port.read.side_effect=[data[:5],data[5:25],data[25:]]
        self.assertEqual(a.exchange('d',1,.5,observer=lambda line:seen.append(line) if line else None),'DONE')
        self.assertEqual(seen,['#D,1,2,1,100,40,0,180,0,0,2','#X,1,1'])
        self.assertEqual(a.port.write.call_count,1)

if __name__=='__main__':unittest.main()
