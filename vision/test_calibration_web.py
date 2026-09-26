"""Verify robot action sequencing and state without connecting hardware."""
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest import mock
import cv2
import numpy as np
import recognition
import calibration_workflow

with mock.patch.dict(sys.modules,{'serial':SimpleNamespace()}):
    import calibration_web as web


class Port:
    def __enter__(self): return self
    def __exit__(self,*args): pass
    def fileno(self): return 99
    def reset_input_buffer(self): pass


class PanelTests(unittest.TestCase):
    def setUp(self):
        self.folder=tempfile.TemporaryDirectory()
        self.panel=web.Panel(Path(self.folder.name)/'settings.json')
        self.panel.adopt(40,0,180,True)

    def tearDown(self): self.folder.cleanup()

    def run_job(self,action,value=None,reply=None,version='RAW GRAB V2'):
        calls=[]
        def request(port,seq,op,number):
            calls.append((op,number))
            if op=='Q': return version
            return reply(op,number) if reply else 'DONE'
        self.panel.motion_lock.acquire()
        self.panel.state['busy']=True
        with mock.patch.object(web,'uart_users',return_value=[]), \
             mock.patch.object(web.serial,'Serial',return_value=Port(),create=True), \
             mock.patch.object(web,'request',side_effect=request), \
             mock.patch.dict(sys.modules,{'fcntl':SimpleNamespace(ioctl=lambda *args:None),'termios':SimpleNamespace(TIOCEXCL=1)}):
            self.panel.job_worker(action,value)
        self.assertFalse(self.panel.state['busy'])
        self.assertFalse(self.panel.motion_lock.locked())
        return calls

    def test_push_split_and_low_position_allowed(self):
        self.assertEqual(self.run_job('push_to',50),[('Q',0),('F',5),('F',5)])
        self.assertEqual(self.panel.state['push_mm'],50)
        self.panel.state['lift_mm']=10
        self.assertEqual(self.run_job('push_step',1),[('Q',0),('F',1)])
        self.assertEqual(self.panel.state['push_mm'],51)

    def test_timeout_marks_unknown_and_does_not_retry(self):
        def fail(op,number): raise TimeoutError('No acknowledgement')
        self.assertEqual(self.run_job('push_to',50,fail),[('Q',0),('F',5)])
        self.assertTrue(self.panel.state['uncertain'])
        self.assertIsNone(self.panel.state['push_mm'])
        with self.assertRaises(ValueError): self.panel.start_job('open')

    def test_cancel_stops_after_last_acknowledged_step(self):
        def cancel(op,number): self.panel.cancel.set();return 'DONE'
        self.assertEqual(self.run_job('push_to',60,cancel),[('Q',0),('F',5)])
        self.assertEqual(self.panel.state['push_mm'],45)
        self.assertFalse(self.panel.state['uncertain'])

    def test_grasp_lowering_and_upper_preserve_push(self):
        self.assertEqual(self.run_job('grasp'),[('Q',0),('O',0),('D',10),('D',20),('D',30),('D',37),('C',0)])
        self.assertEqual(self.panel.state['push_mm'],40)
        self.assertEqual(self.panel.state['claw'],'闭爪')
        self.assertEqual(self.run_job('upper'),[('Q',0),('O',0),('D',27),('D',17),('D',7),('D',0)])
        self.assertEqual(self.panel.state['lift_mm'],0)

    def test_yaw_and_prepare_position_sequences(self):
        self.assertEqual(self.run_job('yaw_to',193),[('Q',0),('R',185),('R',190),('R',193)])
        self.assertEqual(self.panel.state['yaw_deg'],193)
        self.panel.state.update(push_mm=50,lift_mm=20,yaw_deg=190)
        self.assertEqual(self.run_job('prepare'),[('Q',0),('O',0),('D',10),('D',0),
                                                   ('F',-5),('F',-5),('R',185),('R',180)])
        self.assertEqual((self.panel.state['push_mm'],self.panel.state['lift_mm'],self.panel.state['yaw_deg']),(40,0,180))

    def test_raw_v5_prepare_is_single_explicit_command(self):
        def reply(op,number): return 'CAL MANUAL' if op=='A' else 'DONE'
        self.panel.state.update(push_mm=None,lift_mm=None,yaw_deg=None)
        self.assertEqual(self.run_job('prepare',reply=reply,version='RAW GRAB V5'),
                         [('Q',0),('A',0),('P',0)])
        self.assertEqual(self.panel.state['raw_alignment'],'CAL MANUAL')
        self.assertEqual((self.panel.state['push_mm'],self.panel.state['lift_mm'],self.panel.state['yaw_deg']),(40,0,180))
        self.panel.state.update(push_mm=None,lift_mm=None,yaw_deg=None)
        self.assertEqual(self.run_job('prepare',version='CAL PUSH V4'),[('Q',0),('P',0)])
        self.assertEqual((self.panel.state['push_mm'],self.panel.state['lift_mm'],self.panel.state['yaw_deg']),(40,0,180))

    def test_raw_v6_uses_firmware_pose_and_arm_pwm(self):
        ready=False
        def reply(op,number):
            nonlocal ready
            if op=='A': return 'CAL MANUAL'
            if op=='V' and number==0: return 'P+040L000Y180' if ready else 'NOT READY'
            if op=='V' and number==1: return 'W1500Y180'
            if op=='P': ready=True;return 'DONE'
            return 'DONE'
        self.panel.state.update(push_mm=99,lift_mm=12,yaw_deg=177)
        self.assertEqual(self.run_job('query',reply=reply,version='RAW GRAB V6'),
                         [('Q',0),('A',0),('V',0),('V',1)])
        self.assertFalse(self.panel.state['pose_ready'])
        self.assertIsNone(self.panel.state['push_mm'])
        self.assertEqual((self.panel.state['yaw_deg'],self.panel.state['arm_yaw_pwm']),(180,1500))
        self.assertEqual(self.run_job('prepare',reply=reply,version='RAW GRAB V6'),
                         [('Q',0),('A',0),('V',0),('V',1),('P',0),('V',0),('V',1)])
        self.assertTrue(self.panel.state['pose_ready'])
        self.assertEqual((self.panel.state['push_mm'],self.panel.state['lift_mm'],self.panel.state['yaw_deg']),(40,0,180))

    def test_raw_v6_rejects_motion_before_prepare(self):
        def reply(op,number):
            return {'A':'CAL MANUAL','V':'NOT READY' if number==0 else 'W0805Y055'}.get(op,'DONE')
        self.assertEqual(self.run_job('push_step',1,reply,'RAW GRAB V6'),
                         [('Q',0),('A',0),('V',0),('V',1)])
        self.assertIn('准备位',self.panel.state['error'])

    def test_raw_v7_keeps_tenth_mm_and_tenth_degree_commands(self):
        self.assertEqual(web.push_commands(40,42.3,True),[('f',23)])
        self.assertEqual(web.yaw_commands(180.9,190.3,True),[('R',184),('R',188),('R',190),('r',3)])
        for current,target in ((0,360),(360,0),(180.9,190.3),(190.3,180.9)):
            previous=current
            for op,value in web.yaw_commands(current,target,True):
                endpoint=value if op=='R' else previous+value/10
                self.assertLessEqual(abs(endpoint-previous),4.1 if op=='R' else 5)
                previous=endpoint
            self.assertAlmostEqual(previous,target)
        with self.assertRaises(ValueError): web.tenth(42.35,'推出量')
        with self.assertRaises(ValueError): web.push_commands(40,42.3,False)
        pose=dict(push=400,yaw=1800,lift=0)
        def reply(op,number):
            if op=='A': return 'CAL MANUAL'
            if op=='f': pose['push']+=number
            if op=='r': pose['yaw']+=number
            if op=='D': pose['lift']=number
            if op=='V' and number==0:
                return 'P%+04dL%03dY%03d'%(round(pose['push']/10),pose['lift'],round(pose['yaw']/10))
            if op=='V' and number==1: return 'W1500Y%03d'%round(pose['yaw']/10)
            if op=='V' and number==2: return 'T%+05dA%04d'%(pose['push'],pose['yaw'])
            return 'DONE'
        self.panel.state.update(pose_ready=True,pose_source='主控回报')
        calls=self.run_job('push_to',42.3,reply,'RAW GRAB V7')
        self.assertIn(('f',23),calls)
        self.assertEqual(self.panel.state['push_mm'],42.3)
        calls=self.run_job('yaw_to',180.3,reply,'RAW GRAB V7')
        self.assertIn(('r',3),calls)
        self.assertEqual(self.panel.state['yaw_deg'],180.3)
        self.panel.state.update(claw='闭爪',lift_mm=37)
        pose['lift']=37
        self.panel.fine_trial=dict(id='trial',verify_lift_done=False)
        calls=self.run_job('fine_verify','trial',reply,'RAW GRAB V7')
        self.assertIn(('D',27),calls)
        self.assertIn(('D',17),calls)
        self.assertTrue(self.panel.fine_trial['verify_lift_done'])
        self.assertEqual(self.panel.fine_trial['grip_lift_mm'],37)

    def test_camera_session_clears_stale_trial_but_same_mode_preserves_it(self):
        self.panel.fine_trial={'id':'trial'}
        self.panel.frozen_id='frame'
        self.panel.frozen=b'jpeg'
        self.panel.set_vision_mode('material')
        self.assertEqual(self.panel.fine_trial['id'],'trial')
        self.panel.calibration({'operation':'fine_clear'})
        self.assertIsNone(self.panel.fine_trial)
        self.assertIsNone(self.panel.frozen_id)
        self.panel.fine_trial={'id':'next'}
        self.panel.frozen_id='next-frame'
        self.panel.stop_camera()
        self.assertIsNone(self.panel.fine_trial)
        self.assertIsNone(self.panel.frozen_id)

    def test_rejection_or_incompatible_version_sends_no_followup(self):
        self.assertEqual(self.run_job('push_to',50,lambda op,n:'RANGE'),[('Q',0),('F',5)])
        self.assertEqual(self.panel.state['push_mm'],40)
        self.assertEqual(self.run_job('push_to',120,version='CAL PUSH V4'),[('Q',0)])
        self.panel.settings['grab_height_mm']=100
        self.assertEqual(self.run_job('grasp',version='CAL PUSH V4'),[('Q',0)])

    def test_busy_and_adopt_validation(self):
        self.panel.motion_lock.acquire()
        try:
            with self.assertRaises(ValueError): self.panel.start_job('query')
            with self.assertRaises(ValueError): self.panel.adopt(50,0,180,True)
        finally: self.panel.motion_lock.release()
        with self.assertRaises(ValueError): self.panel.adopt(40,0,180,False)

    def test_raw_v3_failure_query_lock_and_explicit_unlock(self):
        def failed(op,number): return 'ALIGN RANGE' if op=='A' else 'DONE'
        self.assertEqual(self.run_job('query',reply=failed,version='RAW GRAB V3'),[('Q',0),('A',0)])
        self.assertEqual(self.panel.state['raw_alignment'],'ALIGN RANGE')
        self.assertEqual(self.run_job('push_to',45,failed,'RAW GRAB V3'),[('Q',0),('A',0)])
        self.assertEqual(self.panel.state['push_mm'],40)
        self.assertEqual(self.run_job('raw_unlock',1,failed,'RAW GRAB V3'),[('Q',0),('A',0),('I',1)])
        self.assertEqual(self.panel.state['raw_alignment'],'CAL MANUAL')
        self.assertEqual(self.panel.state['push_mm'],40)
        self.assertEqual(self.panel.state['lift_mm'],0)

    def test_raw_v3_status_uses_distinct_sequence_from_motion(self):
        sequences=[]
        def request(port,seq,op,number):
            sequences.append((seq,op))
            return {'Q':'RAW GRAB V3','A':'ALIGN OK'}.get(op,'DONE')
        self.panel.motion_lock.acquire()
        with mock.patch.object(web,'uart_users',return_value=[]), mock.patch.object(web.serial,'Serial',return_value=Port(),create=True), mock.patch.object(web,'request',side_effect=request), mock.patch.dict(sys.modules,{'fcntl':SimpleNamespace(ioctl=lambda *args:None),'termios':SimpleNamespace(TIOCEXCL=1)}):
            self.panel.job_worker('push_to',45)
        self.assertEqual(sequences,[(0,'Q'),(1,'A'),(2,'F')])

    def test_pwm_query_is_read_only_and_available_while_alignment_locked(self):
        def reply(op,number):
            if op=='A':return 'ALIGN RANGE'
            self.assertEqual(op,'H')
            return ['P0500E1M2A1','S0083N19999','TICK1'][number]
        self.assertEqual(self.run_job('pwm_query',reply=reply,version='RAW GRAB V4'),[('Q',0),('A',0),('H',0),('H',1),('H',2)])
        self.assertEqual(self.panel.state['claw_pwm'],['P0500E1M2A1','S0083N19999','TICK1'])
        self.assertEqual(self.panel.state['push_mm'],40)
        self.assertEqual(self.run_job('pwm_query',reply=reply,version='RAW GRAB V3'),[('Q',0),('A',0)])

    def test_save_validate_and_export_firmware_config(self):
        unlimited=web.validate_settings({'max_total_mm':0})
        self.assertEqual(unlimited['max_total_mm'],0)
        self.assertIn('#define RAW_ALIGN_MAX_TOTAL_MM 0.0f',web.render_header(unlimited))
        for values in ({'xx':float('nan')},{'confirmations':True},{'center_u':640},{'grab_height_mm':136},{'unknown':1},{'max_rounds':2,'confirmations':3}):
            with self.assertRaises(ValueError): web.validate_settings(values)
        self.panel.save_settings({'center_v':185,'xy':-.03})
        again=web.Panel(self.panel.settings_path)
        self.assertEqual(again.settings['center_v'],185)
        header=web.render_header(again.settings)
        self.assertIn('#define RAW_IMAGE_CENTER_V 185.0f',header)
        self.assertIn('#define RAW_ALIGN_XY_MM_PER_PX -0.03f',header)
        self.assertIn('#define RAW_DEBUG_YAW_COMMAND_DEG 187.900000f',header)


if __name__=='__main__': unittest.main()
