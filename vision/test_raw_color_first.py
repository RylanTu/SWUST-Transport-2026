import ast
import itertools
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
from height_grasp import GraspDistanceError
from raw_color_first import pending_colours, pending_circles


class ColorFirstTests(unittest.TestCase):
    def test_masks_are_stateless_and_include_all_six_colours(self):
        for mask in range(1,64):
            self.assertEqual(pending_colours('&%02X'%mask),tuple(str(c) for c in range(1,7) if mask&(1<<(c-1))))
        for request in ('&00','&40','&GG','&+1','&1','&123'):
            with self.assertRaises(ValueError):pending_colours(request)

    def test_one_shared_candidate_search_excludes_unwanted_colours(self):
        frame=np.zeros((480,640,3),np.uint8)
        detector=Mock(return_value=[dict(color=str(c),u=200,v=200) for c in range(1,7)])
        rows=pending_circles(frame,('1','3','5'),detector,None,36,None,None,0)
        self.assertEqual([r['color'] for r in rows],['1','3','5'])
        detector.assert_called_once_with(frame,36,fast_search=True,allow_black=True,hough_param2=15,target_color=('1','3','5'))

    def test_locked_candidate_uses_local_search_then_recovers_full_view(self):
        detector=Mock(return_value=[])
        with patch('raw_color_first.target_circles',return_value=[dict(color='3')]) as local:
            pending_circles(None,('1','3'),detector,None,36,(200,200),'3',0)
            local.assert_called_once()
            detector.assert_not_called()
            pending_circles(None,('1','3'),detector,None,36,(200,200),'3',4)
            detector.assert_called_once()

    def test_empty_fast_search_falls_back_to_broad_search(self):
        recovered=dict(color='1',u=100,v=100,r=36)
        detector=Mock(side_effect=[[],[recovered]])
        rows=pending_circles(None,('1',),detector,None,36,None,None,0)
        self.assertEqual(rows,[recovered])
        self.assertTrue(detector.call_args_list[0][1]['fast_search'])
        self.assertNotIn('fast_search',detector.call_args_list[1][1])

    def test_second_miss_releases_local_lock_and_uses_broad_search(self):
        detector=Mock(return_value=[])
        with patch('raw_color_first.target_circles',return_value=[]) as local:
            pending_circles(None,('1','3'),detector,None,36,(200,200),'3',1)
            self.assertEqual(local.call_count,1)
            pending_circles(None,('1','3'),detector,None,36,(200,200),'3',2)
            self.assertEqual(local.call_count,1)
            self.assertEqual(detector.call_count,2)
            self.assertNotIn('fast_search',detector.call_args[1])

    def test_local_miss_recovers_in_same_frame_and_old_colour_lock_is_ignored(self):
        row=dict(color='5',u=376,v=254,r=36)
        detector=Mock(return_value=[row])
        with patch('raw_color_first.target_circles',return_value=[]) as local:
            self.assertEqual(pending_circles(None,('5',),detector,None,36,(376,254),'5',0),[row])
            self.assertEqual(local.call_count,1)
            detector.assert_called_once()
            self.assertNotIn('fast_search',detector.call_args[1])
            self.assertEqual(pending_circles(None,('5',),detector,None,36,(376,254),'3',0),[row])
            self.assertEqual(local.call_count,1)

    def test_no_valid_fast_candidate_uses_broad_recovery_on_next_frame(self):
        detector=Mock(return_value=[dict(color='1',u=200,v=200,r=36)])
        pending_circles(None,('1',),detector,None,36,None,None,1)
        self.assertNotIn('fast_search',detector.call_args[1])

    def test_recovered_colour_skips_failed_crop_until_confirmation(self):
        black=dict(color='5',u=376,v=254,r=36)
        detector=Mock(return_value=[black])
        state={}
        with patch('raw_color_first.target_circles',return_value=[]) as local:
            for _ in range(3):
                self.assertEqual(pending_circles(None,('5',),detector,None,36,
                                                (376,254),'5',0,state),[black])
            self.assertEqual(local.call_count,1)
            self.assertEqual(detector.call_count,3)
            pending_circles(None,('3',),detector,None,36,(376,254),'3',0,state)
            self.assertEqual(local.call_count,2)
            pending_circles(None,('5',),detector,None,36,None,None,2,state)
            self.assertEqual(state,{})
            pending_circles(None,('3',),detector,None,36,(376,254),'3',0,state)
            self.assertEqual(local.call_count,3)

    def test_initial_broad_search_keeps_fast_tracking_when_crop_works(self):
        black=dict(color='5',u=376,v=254,r=36)
        detector=Mock(side_effect=[[],[black]])
        state={}
        with patch('raw_color_first.target_circles',return_value=[black]) as local:
            pending_circles(None,('3','5'),detector,None,36,None,None,0,state)
            self.assertEqual(pending_circles(None,('3','5'),detector,None,36,
                                            (376,254),'5',0,state),[black])
            local.assert_called_once()
            self.assertEqual(detector.call_count,2)

    def test_blurred_real_red_remains_recoverable(self):
        import json
        import cv2
        import recognition
        folder=Path(__file__).with_name('testdata')/'six_color_20261010'
        frame=cv2.imread(str(next(folder.glob('*093020*.jpg'))))
        frame=cv2.GaussianBlur(frame,(5,5),1.2)
        config=json.loads((folder/'colors.json').read_text(encoding='utf-8'))
        with patch.object(recognition.COLOR_CALIBRATION,'saved',config):
            rows=pending_circles(frame,('1',),recognition.material_top_circles,
                                 recognition.color_mask,36,None,None,0)
        self.assertTrue(any(row['color']=='1' and np.hypot(row['u']-414,row['v']-417)<6 for row in rows))

    def run_target(self, observations, unreachable=()):
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run_height_grasp_target')
        sent=[];frames=iter(range(100));ticks=itertools.count()
        def solve(config,u,v,*args,**kw):
            if u in unreachable:raise GraspDistanceError('test outside')
            return dict(x_mm=10,y_mm=20,push_mm=100,yaw_deg=180,lift_mm=45,correction_x_mm=0,correction_y_mm=0)
        scope=dict(np=np,time=SimpleNamespace(monotonic=lambda:next(ticks)),
            cv2=SimpleNamespace(remap=lambda f,*a:f,INTER_LINEAR=1),cap=object(),
            prepare_raw_camera=lambda:None,read_raw_frame=lambda c:next(frames),MSG_POSITION=80,
            undistort_maps=lambda *a:(None,None),material_top_circles=None,color_mask=None,
            select_top_candidate=lambda rows,c:max(rows,key=lambda r:r['quality']),
            candidate_region_is_full=lambda *a:True,load_height_vision_config=lambda:dict(camera_matrix=np.eye(3),distortion=[0]*5),
            resolve_height_grasp=lambda c,color,h:140,compensated_pose=solve,solve_height_grasp=solve,
            center_bias=lambda *a:(0,0),pixel_at_reference_height=lambda c,u,v,h:(u,v),
            GraspDistanceError=GraspDistanceError,send_data=lambda *a:sent.append(a))
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<raw-target>','exec'),scope)
        with patch('raw_color_first.pending_circles',side_effect=observations):
            scope['run_height_grasp_target']('1',allowed_colors=('1','3','5'))
        return sent

    def test_visible_black_can_precede_red_and_requires_two_frames(self):
        black=dict(color='5',u=350,v=200,r=36,quality=.9)
        self.assertEqual(self.run_target([[black],[black]]),[('035002005F',80)])

    def test_colour_switch_resets_confirmation_and_outside_does_not_block_other_colour(self):
        black=dict(color='5',u=350,v=200,r=36,quality=.9)
        red=dict(color='1',u=400,v=200,r=36,quality=.8)
        self.assertEqual(self.run_target([[black],[red],[red]]),[('040002001F',80)])
        self.assertEqual(self.run_target([[black,red],[black,red]],unreachable=(350,)),[('040002001F',80)])

    def test_request_parser_retains_split_mask_and_following_command(self):
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='receive_data')
        serial=SimpleNamespace(in_waiting=1,readline=lambda:b'&0')
        scope=dict(ser=serial,_serial_pending='')
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<serial>','exec'),scope)
        self.assertIsNone(scope['receive_data']())
        serial.readline=lambda:b'7\nj'
        self.assertEqual(scope['receive_data'](),'&07')
        serial.in_waiting=0
        self.assertEqual(scope['receive_data'](),'j')


if __name__=='__main__':unittest.main()
