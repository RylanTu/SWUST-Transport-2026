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
    def test_query_timeout_explains_dedicated_firmware_without_moving(self):
        self.panel.motion_lock.acquire()
        with mock.patch.object(web,'uart_users',return_value=[]), mock.patch.object(web.serial,'Serial',return_value=Port(),create=True), mock.patch.object(web,'request',side_effect=TimeoutError('no response')) as query, mock.patch.dict(sys.modules,{'fcntl':SimpleNamespace(ioctl=lambda *args:None),'termios':SimpleNamespace(TIOCEXCL=1)}):
            self.panel.job_worker('query',None)
        self.assertEqual(query.call_count,1)
        self.assertEqual(query.call_args[0][1:],(0,'Q',0))
        self.assertIn('RawGraspDebug.hex',self.panel.state['error'])

    def test_placement_already_at_target_sends_only_pose_queries(self):
        def response(op,n):
            if op=='A':return 'CAL MANUAL'
            if op=='V':return ('P+010L000Y180','W1500Y180','T+0100A1800')[n]
            raise AssertionError('An already positioned axis must not receive '+op)
        for action,target in [('placement_lift_to',0),('placement_push_to',10),
                              ('placement_yaw_to',180)]:
            calls=self.run_job(action,target,response,version='RAW GRAB V7')
            self.assertEqual(calls,[('Q',0),('A',0),('V',0),('V',1),('V',2)])
            self.assertIsNone(self.panel.state['error'])

    def test_placement_bulk_moves_once_and_preserves_decimal_pose(self):
        pose=dict(push=10.0,yaw=180.0,lift=0,fraction=0)
        def response(op,n):
            if op=='A':return 'CAL MANUAL'
            if op=='E':
                if n==-1:return 'BULK V1'
                pose['fraction']=n;return 'DONE'
            if op=='Z':pose['yaw']=n+pose['fraction']/10;return 'DONE'
            if op=='N':pose['push']=n+pose['fraction']/10;return 'DONE'
            if op=='M':pose['lift']=n;return 'DONE'
            if op=='V':
                if n==0:return 'P%+04dL%03dY%03d'%(round(pose['push']),pose['lift'],round(pose['yaw']))
                if n==1:return 'W1500Y%03d'%round(pose['yaw'])
                return 'T%+05dA%04d'%(round(pose['push']*10),round(pose['yaw']*10))
            return 'DONE'
        for action,target,operation in [('placement_yaw_to',190.3,'Z'),
                                        ('placement_push_to',83.7,'N'),
                                        ('placement_lift_to',127,'M')]:
            calls=self.run_job(action,target,response,version='RAW GRAB V7')
            self.assertEqual(sum(op==operation for op,_ in calls),1)
            self.assertFalse(any(op in ('R','r','F','f','D') for op,_ in calls))
            self.assertIsNone(self.panel.state['error'])
        self.assertEqual(self.panel.state['yaw_deg'],190.3)
        self.assertEqual(self.panel.state['push_mm'],83.7)
        self.assertEqual(self.panel.state['lift_mm'],127)

    def test_old_v7_has_no_bulk_motion_fallback(self):
        def response(op,n):
            if op=='A':return 'CAL MANUAL'
            if op=='V':return ('P+010L000Y180','W1500Y180','T+0100A1800')[n]
            return 'RANGE'
        calls=self.run_job('placement_yaw_to',190,response,version='RAW GRAB V7')
        self.assertEqual(calls[-1],('E',-1))
        self.assertFalse(any(op in ('Z','R','r') for op,_ in calls))
        self.assertIn('BULK V1',self.panel.state['error'])

    def test_old_v7_rejects_station_align_without_sending_motion(self):
        def response(op,n):
            if op=='A':return 'CAL MANUAL'
            if op=='V':return ('P+040L000Y180','W1500Y180','T+0400A1800')[n]
            return 'RANGE'
        calls=self.run_job('station_align',0,response,version='RAW GRAB V7')
        self.assertEqual(calls,[('Q',0),('A',0),('V',0),('V',1),('V',2),('K',0)])
        self.assertIn('重新烧录',self.panel.state['error'])

    def setUp(self):
        self.folder=tempfile.TemporaryDirectory()
        self.panel=web.Panel(Path(self.folder.name)/'settings.json')
        self.panel.adopt(40,0,180,True)

    def tearDown(self): self.folder.cleanup()

    def test_mechanical_fit_saves_with_jetson_numpy(self):
        for push,distance,role in ((40,122,'train'),(60,152,'train'),
                                   (80,172,'check'),(80,172,'train')):
            self.panel.calibration(dict(operation='mechanical_point',push_mm=push,
                                        distance_mm=distance,role=role))
        self.panel.calibration(dict(operation='fit_mechanical'))
        saved=calibration_workflow.Workflow(Path(self.folder.name)/'calibration_workflow.json').snapshot()
        self.assertEqual(len(saved['mechanical_points']),4)
        self.assertLessEqual(saved['mechanical']['max_check_error_mm'],3)

    def test_clear_fifth_board_preserves_other_calibration_data(self):
        workflow=self.panel.workflow
        workflow.data.update(points=[{'id':'P%02d'%i} for i in range(1,76)],
                             plane={'old':True},arm_xy_fit={'old':True},
                             height_grasp={'mapping_source':'measured_plane'},
                             mechanical_points=[{'push_mm':40,'distance_mm':122,'role':'train'}])
        workflow.save()
        self.panel.calibration(dict(operation='clear_board',board=5))
        saved=calibration_workflow.Workflow(Path(self.folder.name)/'calibration_workflow.json').snapshot()
        self.assertEqual([point['id'] for point in saved['points']],
                         ['P%02d'%i for i in range(1,61)])
        self.assertIsNone(saved['plane'])
        self.assertIsNone(saved['arm_xy_fit'])
        self.assertIsNone(saved['height_grasp'])
        self.assertEqual(len(saved['mechanical_points']),1)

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

    def test_absolute_push_limit_190_accepts_endpoint_and_blocks_jog(self):
        self.panel.adopt(189,0,180,True)
        self.assertEqual(self.run_job('push_to',190),[('Q',0),('F',1)])
        self.assertEqual(self.panel.state['push_mm'],190)
        self.assertEqual(self.run_job('push_step',1),[('Q',0)])
        self.assertIn('190mm',self.panel.state['error'])
        self.assertEqual(self.panel.state['push_mm'],190)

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
        self.assertEqual(self.run_job('grasp'),[('Q',0),('O',0),('D',10),('D',20),('D',30),('D',40),('D',45),('C',0)])
        self.assertEqual(self.panel.state['push_mm'],40)
        self.assertEqual(self.panel.state['claw'],'闭爪')
        self.assertEqual(self.run_job('upper'),[('Q',0),('O',0),('D',35),('D',25),('D',15),('D',5),('D',0)])
        self.assertEqual(self.panel.state['lift_mm'],0)

    def test_one_mm_lift_jog_keeps_claw_closed(self):
        self.panel.state.update(lift_mm=45,claw='闭爪')
        self.assertEqual(self.run_job('lift_to',44),[('Q',0),('D',44)])
        self.assertEqual(self.run_job('lift_to',45),[('Q',0),('D',45)])
        self.assertEqual(self.panel.state['claw'],'闭爪')
        with self.assertRaisesRegex(ValueError,'整数毫米'):
            self.panel.start_job('lift_to',44.5)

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

    def test_manual_final_pose_is_saved_after_grasp_and_lift(self):
        # A real operator can refine yaw/push beyond the prediction before gripping.
        config=dict(pivot_x_mm=0,pivot_y_mm=0,reach_offset_mm=90,
                    reach_per_push=1,yaw_center_deg=180,yaw_sign=-1)
        actual_x,actual_y=web.arm_xy_at_pose(config,197,199.1)
        self.panel.workflow.data['height_grasp']=config
        self.panel.fine_trial=dict(id='manual',u=350,v=200,color='2',height_mm=140,
                                   push_mm=196,yaw_deg=195.8,lift_mm=45,
                                   baseline_x_mm=actual_x-5,baseline_y_mm=actual_y,
                                   center_match=web.match_center([],350,200,'2'),
                                   verify_lift_done=False)
        self.panel.state.update(push_mm=197,lift_mm=36,yaw_deg=199.1,claw='开爪',
                                pose_ready=True,pose_source='主控回报')
        hardware=dict(push_tenth=1970,yaw_tenth=1991,lift=36)
        def reply(op,number):
            if op=='A': return 'CAL MANUAL'
            if op=='D': hardware['lift']=number
            if op=='V' and number==0:
                return 'P%+04dL%03dY%03d'%(round(hardware['push_tenth']/10),
                                             hardware['lift'],round(hardware['yaw_tenth']/10))
            if op=='V' and number==1: return 'W1606Y%03d'%round(hardware['yaw_tenth']/10)
            if op=='V' and number==2: return 'T%+05dA%04d'%(hardware['push_tenth'],hardware['yaw_tenth'])
            return 'DONE'
        calls=self.run_job('fine_grasp','manual',reply,'RAW GRAB V7')
        self.assertIn(('C',0),calls)
        self.assertNotIn(('O',0),calls)
        self.assertFalse(any(op=='D' for op,_ in calls))
        self.assertEqual(hardware['lift'],36)
        self.run_job('fine_verify','manual',reply,'RAW GRAB V7')
        self.assertTrue(self.panel.fine_trial['verify_lift_done'])
        with mock.patch.object(web,'uart_users',return_value=[]), \
             mock.patch.object(web.serial,'Serial',return_value=Port(),create=True), \
             mock.patch.object(web,'request',side_effect=lambda port,seq,op,number:
                               'RAW GRAB V7' if op=='Q' else reply(op,number)), \
             mock.patch.dict(sys.modules,{'fcntl':SimpleNamespace(ioctl=lambda *args:None),
                                          'termios':SimpleNamespace(TIOCEXCL=1)}):
            result=self.panel.calibration(dict(operation='fine_record',trial_id='manual',confirmed=True))
        self.assertEqual(result['sample_count'],1)
        sample=self.panel.workflow.snapshot()['height_grasp']['fine_grasp_samples'][0]
        self.assertEqual((sample['push_mm'],sample['yaw_deg'],sample['lift_mm']),(197,199.1,36))
        self.assertAlmostEqual(sample['actual_x_mm'],actual_x)
        self.assertAlmostEqual(result['residual_mm'],5)

    def test_undo_grasp_also_removes_its_confirmed_circle_label(self):
        self.panel.workflow.data['height_grasp']={'target_height_mm':140}
        grasp=dict(id='confirmed',u=100,v=80,height_mm=140,
                   predicted_x_mm=10,predicted_y_mm=20,actual_x_mm=11,actual_y_mm=20)
        circle=dict(id='confirmed',color='2',status='matched',auto_u=99,auto_v=80,
                    manual_u=100,manual_v=80)
        self.panel.workflow.add_fine_grasp_sample(grasp,circle)
        saved=self.panel.workflow.snapshot()['height_grasp']
        self.assertEqual(len(saved['material_center_samples']),1)
        self.panel.workflow.remove_last_fine_grasp_sample()
        self.assertEqual(self.panel.workflow.snapshot()['height_grasp']['material_center_samples'],[])

    def test_freeze_keeps_detected_centres_with_that_frame(self):
        import time
        self.panel.raw_frame=np.zeros((480,640,3),np.uint8)
        self.panel.jpeg_at=time.monotonic()
        red=dict(u=100.0,v=80.0,r=34.0,color='1',quality=.8)
        yellow=dict(u=200.0,v=90.0,r=36.0,color='2',quality=.9)
        image=SimpleNamespace(tobytes=lambda:b'jpeg')
        seen=[]
        def detect(frame,radius,allow_black=False,**kwargs):
            seen.append((int(frame[0,0,0]),radius,allow_black))
            return [red,yellow] if len(seen)==1 else []
        with mock.patch.object(self.panel.workflow,'correct',side_effect=lambda frame:np.full_like(frame,7)), \
             mock.patch.object(web,'material_top_circles',side_effect=detect), \
             mock.patch.object(web.cv2,'imencode',return_value=(True,image),create=True):
            result=self.panel.calibration({'operation':'freeze'})
        self.assertEqual(seen,[(7,None,False),(7,None,True),(7,36,True)])
        self.assertEqual([row['color'] for row in result['candidates']],['1','2'])
        self.assertEqual(self.panel.frozen_candidates,result['candidates'])
        self.assertEqual(self.panel.frozen_id,result['frame_id'])

    def test_preview_candidates_keep_large_colour_tops_and_restrict_yellow(self):
        red=dict(u=355.5,v=383.5,r=43.5,color='1')
        green=dict(u=230,v=200,r=50,color='4')
        yellow=dict(u=320,v=180,r=44,color='2')
        black=dict(u=110,v=120,r=40,color='5')
        with mock.patch.object(web,'material_top_circles',side_effect=[[red,green,yellow],[black]]) as detect:
            found=web.material_candidates(None)
        self.assertEqual([row['color'] for row in found],['1','4','5'])
        self.assertEqual(detect.call_count,2)

    def test_preview_picks_complete_red_top_in_real_raw_frame(self):
        frame=cv2.imread(str(Path(__file__).with_name('testdata')/'raw_ground_rim_confusion.jpg'))
        config=dict(ground_h=np.eye(3).tolist(),camera_x_mm=342,camera_y_mm=213)
        red=[row for row in web.material_candidates(frame,config) if row['color']=='1']
        self.assertEqual(len(red),1)
        self.assertAlmostEqual(red[0]['v'],428,delta=6)

    def test_preview_hides_clipped_raw_top(self):
        frame=cv2.imread(str(Path(__file__).with_name('testdata')/'raw_top_clipped.jpg'))
        config=dict(ground_h=np.eye(3).tolist(),camera_x_mm=342,camera_y_mm=213)
        self.assertFalse(any(row['color']=='1' for row in web.material_candidates(frame,config)))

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
        self.assertIn('#define RAW_DEBUG_YAW_COMMAND_DEG 180.000000f',header)


if __name__=='__main__': unittest.main()
