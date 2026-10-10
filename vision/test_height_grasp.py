import ast
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest import mock
from types import SimpleNamespace
import numpy as np
from height_grasp import (calibrate, solve, header, target_height_mm, pixel_at_reference_height,
                          arm_xy_at_pose, fine_offset, compensated_pose, pixel_for_body_xy_at_reference)
from height_grasp import fine_grid_plan, GraspDistanceError
from calibration_workflow import Workflow


def add_target_search_stubs(scope):
    scope['GraspDistanceError']=GraspDistanceError
    # Geometry/state-machine tests use symbolic frames. The real cropped
    # detector and map-cache behaviour are exercised in test_material_circle_fast.
    scope['undistort_maps'] = lambda *args: (None, None)
    scope['target_circles'] = lambda frame, color, detector, mask, radius, previous, **kw: [
        row for row in detector(frame, radius, allow_black=str(color)=='5', hough_param2=15)
        if str(row['color']) == str(color)]


def fixture():
    # Synthetic geometry only; never installed on hardware.
    return dict(corners_xy_mm=[[-100,100],[100,100],[100,300],[-100,300]],
        camera_x_mm=0,camera_y_mm=0,camera_height_mm=400,target_height_mm=100,
        pivot_x_mm=0,pivot_y_mm=0,reach_offset_mm=100,reach_per_push=1,
        yaw_center_deg=180,yaw_sign=1,lift_zero_height_mm=135,lift_per_mm=1,
        push_min_mm=-122,push_max_mm=65,yaw_min_deg=150,yaw_max_deg=210)


class HeightGraspTests(unittest.TestCase):
    def test_affine_fit_supports_jetson_numpy_without_none_rcond(self):
        from height_grasp import _fine_affine
        rows=tuple((x,y,2+.01*x,-3+.02*y)
                   for x in (-60,-20,20,60) for y in (100,140,180))
        original=np.linalg.lstsq
        def old_numpy(a,b,rcond):
            if rcond is None:raise TypeError('must be real number, not NoneType')
            self.assertGreater(rcond,0)
            return original(a,b,rcond=rcond)
        _fine_affine.cache_clear()
        try:
            with mock.patch.object(np.linalg,'lstsq',side_effect=old_numpy) as call:
                model=_fine_affine(rows)
                np.testing.assert_allclose(np.array([1,0,140/200])@model,[2,-.2],atol=1e-10)
                self.assertEqual(call.call_count,1)
        finally:_fine_affine.cache_clear()

    def test_legacy_250_limit_is_capped_at_190_in_mapping_and_export(self):
        data=fixture()
        data.update(push_max_mm=250,reach_offset_mm=0,yaw_min_deg=0,yaw_max_deg=360)
        c=calibrate(data)
        self.assertEqual(c['push_max_mm'],190)
        solve(c,319.5,((189-100)/200)*479,height=0)
        with self.assertRaisesRegex(GraspDistanceError,'190'):
            solve(c,319.5,((191-100)/200)*479,height=0)
        self.assertIn('RH_PUSH_MAX_MM 190.0f',header(c))
    def test_raw_flow_waits_and_does_not_move_chassis(self):
        root=Path(__file__).resolve().parents[1]
        source=(root/'firmware/app/raw_height_grasp.h').read_text(encoding='utf-8')
        self.assertNotIn('move_all1(',source)
        self.assertNotIn('nav_camera_adjust',source)
        main=(root/'firmware/app/main.c').read_text(encoding='utf-8')
        start=main.index('static uint8_t collect_batch(',main.index('#include "raw_height_grasp.h"'))
        self.assertIn('returnraw_height_collect(batch,plan,stats);',''.join(main[start:start+180].split()))
        self.assertIn('nav_camera_adjust(coarse_move_x, coarse_move_y',main)

    def test_height_and_offset_rays(self):
        c=calibrate(fixture())
        self.assertAlmostEqual(solve(c,319.5,239.5)['y_mm'],150)
        self.assertAlmostEqual(solve(c,319.5,239.5)['push_mm'],50)
        self.assertAlmostEqual(solve(c,319.5,239.5,120)['y_mm'],140)
        self.assertAlmostEqual(solve(c,319.5,239.5)['yaw_deg'],180)

    def test_height_input_prefers_explicit_then_color_then_common(self):
        c=calibrate(dict(fixture(),raw_object_height_mm=140,target_height_by_color_mm={'2':120}))
        self.assertEqual(target_height_mm(c,'1'),140)
        self.assertEqual(target_height_mm(c,'2'),120)
        self.assertEqual(target_height_mm(c,'2',140.04),140.04)
        with self.assertRaises(ValueError): target_height_mm(c,'2',400)

    def test_visual_height_pixel_matches_fixed_reference_solution(self):
        c=calibrate(fixture())
        c['pixel_input']='undistorted'
        u,v=350,200
        desired=solve(c,u,v,120,input_undistorted=True)
        compensated=pixel_at_reference_height(c,u,v,120)
        unchanged_mcu=solve(c,*compensated,input_undistorted=True)
        self.assertAlmostEqual(desired['x_mm'],unchanged_mcu['x_mm'],places=5)
        self.assertAlmostEqual(desired['y_mm'],unchanged_mcu['y_mm'],places=5)
        self.assertEqual(pixel_at_reference_height(c,u,v,100),(u,v))

    def test_fine_grasp_sample_corrects_nearby_top_at_measured_height(self):
        c=calibrate(fixture());c['pixel_input']='undistorted'
        base=solve(c,350,200,120,input_undistorted=True)
        actual_x=base['x_mm']+5;actual_y=base['y_mm']-3
        polar=__import__('height_grasp').polar_inverse(actual_x,actual_y,c)
        recovered=arm_xy_at_pose(c,polar['push_mm'],polar['yaw_deg'])
        self.assertAlmostEqual(recovered[0],actual_x,places=5)
        self.assertAlmostEqual(recovered[1],actual_y,places=5)
        c['fine_grasp_samples']=[dict(predicted_x_mm=base['x_mm'],predicted_y_mm=base['y_mm'],
                                      actual_x_mm=actual_x,actual_y_mm=actual_y,height_mm=120)]
        corrected=compensated_pose(c,350,200,120,input_undistorted=True)
        self.assertAlmostEqual(corrected['x_mm'],actual_x)
        self.assertAlmostEqual(corrected['y_mm'],actual_y)
        u,v=pixel_for_body_xy_at_reference(c,corrected['x_mm'],corrected['y_mm'])
        mcu=solve(c,u,v,input_undistorted=True)
        self.assertAlmostEqual(mcu['x_mm'],actual_x,places=5)
        self.assertAlmostEqual(mcu['y_mm'],actual_y,places=5)
        self.assertEqual(fine_offset(c,base['x_mm']+200,base['y_mm'],120),(0,0))

    def test_dense_position_fit_ignores_lift_and_refits_on_sample_edit(self):
        rows=[dict(predicted_x_mm=x,predicted_y_mm=y,actual_x_mm=x+4,
                   actual_y_mm=y-6,height_mm=140,lift_mm=25)
              for x in (-60,-20,20,60) for y in (100,160,220)]
        c={'fine_grasp_samples':rows}
        before=fine_offset(c,0,155,140)
        self.assertAlmostEqual(before[0],4)
        self.assertAlmostEqual(before[1],-6)
        for r in rows:r['lift_mm']=45
        self.assertEqual(before,fine_offset(c,0,155,140))
        for r in rows:r['actual_y_mm']-=2
        self.assertAlmostEqual(fine_offset(c,0,155,140)[1],-8)
        # A different observation plane cannot inherit this global trend.
        self.assertEqual(fine_offset(c,0,155,250),(0,0))
        # Exact taught positions keep the confirmed pose.
        self.assertEqual(fine_offset(c,-60,100,140),(4,-8))
        far=fine_offset(c,1000,1000,140)
        self.assertLessEqual(np.linalg.norm(far),np.hypot(4,8))

    def test_fine_grid_plans_40_points_but_only_marks_reachable_points(self):
        c=calibrate(fixture());c['pixel_input']='undistorted'
        plan=fine_grid_plan(c,120,input_undistorted=True)
        self.assertEqual(len(plan['points']),40)
        self.assertEqual(plan['total'],40)
        self.assertGreater(plan['reachable'],0)
        self.assertLess(plan['reachable'],40)
        point=plan['points'][plan['suggested']-1]
        c['fine_grasp_samples']=[dict(u=point['u'],v=point['v'],height_mm=120,
                                      predicted_x_mm=0,predicted_y_mm=0,
                                      actual_x_mm=0,actual_y_mm=0)]
        next_plan=fine_grid_plan(c,120,input_undistorted=True)
        self.assertEqual(next_plan['sampled'],1)
        self.assertNotEqual(next_plan['suggested'],point['index'])

    def test_fine_samples_persist_up_to_80(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'calibration.json'
            workflow=Workflow(path)
            workflow.data['height_grasp']={'target_height_mm':145}
            for i in range(80):
                row=dict(u=i,v=i,height_mm=140,predicted_x_mm=i*10,
                         predicted_y_mm=20,actual_x_mm=i*10+2,actual_y_mm=20)
                self.assertEqual(workflow.add_fine_grasp_sample(row),i+1)
            self.assertEqual(len(Workflow(path).snapshot()['height_grasp']['fine_grasp_samples']),80)
            with self.assertRaises(ValueError):
                workflow.add_fine_grasp_sample(dict(u=99,v=99,height_mm=140,
                    predicted_x_mm=900,predicted_y_mm=20,actual_x_mm=902,actual_y_mm=20))

    def test_fine_record_requires_20mm_lift_and_operator_confirmation(self):
        tree=ast.parse(Path(__file__).with_name('calibration_web.py').read_text(encoding='utf-8'))
        functions=[node for node in tree.body if isinstance(node,ast.FunctionDef) and
                   node.name in ('fine_verify_commands','check_fine_record')]
        scope={}
        exec(compile(ast.Module(body=functions,type_ignores=[]),'<fine>', 'exec'),scope)
        commands,target=scope['fine_verify_commands'](dict(claw='闭爪',lift_mm=37))
        self.assertEqual(commands,[('D',27),('D',17)])
        self.assertEqual(target,17)
        with self.assertRaises(ValueError):
            scope['fine_verify_commands'](dict(claw='开爪',lift_mm=37))
        with self.assertRaises(ValueError):
            scope['fine_verify_commands'](dict(claw='闭爪',lift_mm=19))
        trial=dict(verify_lift_done=True,verify_lift_mm=17,verify_push_mm=60,verify_yaw_deg=180)
        pose=dict(pose_ready=True,pose_source='主控回报',claw='闭爪',lift_mm=17,push_mm=60,yaw_deg=180)
        scope['check_fine_record'](trial,pose,True)
        for changed_trial,changed_pose,confirmed in (
                (trial,pose,False),(dict(trial,verify_lift_done=False),pose,True),
                (trial,dict(pose,lift_mm=18),True),(trial,dict(pose,claw='开爪'),True)):
            with self.assertRaises(ValueError):
                scope['check_fine_record'](changed_trial,changed_pose,confirmed)

    def test_invalid_and_unreachable(self):
        c=calibrate(fixture())
        for uv in ((0,0),(319,479),(float('nan'),20)):
            with self.assertRaises(ValueError): solve(c,*uv)
        with self.assertRaises(ValueError): solve(c,319,200,400)
        f=fixture();f['push_max_mm']=-123
        with self.assertRaises(ValueError): calibrate(f)

    def test_full_frame_fit_maps_outside_sampled_hull(self):
        hull=[[300,180],[340,180],[340,220],[300,220]]
        legacy=calibrate(dict(fixture(),sampled_pixel_hull=hull))
        with self.assertRaisesRegex(ValueError,'标定点覆盖范围外'):
            solve(legacy,350,200)
        fitted=calibrate(dict(fixture(),sampled_pixel_hull=hull,full_frame_fit=True))
        self.assertAlmostEqual(solve(fitted,350,200)['push_mm'],solve(calibrate(fixture()),350,200)['push_mm'])
        self.assertIn('#define RAW_FULL_FRAME_FIT 1',header(fitted))
        with self.assertRaisesRegex(ValueError,'画面内'):
            solve(fitted,640,200)

    def test_fixed_raw_grasp_lift_is_separate_from_object_height(self):
        f=fixture()
        del f['lift_zero_height_mm'],f['lift_per_mm']
        f['grasp_lift_mm']=37
        f['target_height_mm']=145
        c=calibrate(f)
        self.assertEqual(solve(c,319.5,239.5)['lift_mm'],37)
        self.assertIn('#define RH_GRASP_LIFT_MM',header(c))

    def test_firmware_matches_python(self):
        root=Path(__file__).resolve().parents[1]
        src=(root/'firmware/app/raw_height_grasp.h').read_text()
        src=src[:src.index('static uint8_t raw_height_wait_prefetched')]+'\n#endif\n'
        src=src.replace('#include "arm_motion_boundary.h"\n','')
        c=calibrate(fixture())
        expected=solve(c,350,200)
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d);(folder/'raw_height_config.h').write_text(header(c))
            code='#include <stdint.h>\n#include <assert.h>\n'+src+'\nint main(void){float p,y,l; assert(raw_height_solve(350,200,&p,&y,&l));'
            code+='assert(fabsf(p-%.9f)<.001f && fabsf(y-%.9f)<.001f && fabsf(l-%.9f)<.001f);'%(expected['push_mm'],expected['yaw_deg'],expected['lift_mm'])
            code+='assert(!raw_height_solve(0,0,&p,&y,&l)); assert(!raw_height_solve(319,479,&p,&y,&l));return 0;}\n'
            (folder/'test.c').write_text(code)
            subprocess.run(['gcc','-std=c99','-Wall','-Werror',str(folder/'test.c'),'-lm','-o',str(folder/'test.exe')],check=True)
            subprocess.run([str(folder/'test.exe')],check=True)

    def test_firmware_full_frame_accepts_extrapolated_pixel(self):
        root=Path(__file__).resolve().parents[1]
        firmware_header=root/'firmware/app/raw_height_grasp.h'
        if not firmware_header.exists():
            firmware_header=Path(__file__).with_name('raw_height_grasp.h')
        source=firmware_header.read_text()
        source=source[:source.index('static uint8_t raw_height_wait_prefetched')]+'\n#endif\n'
        source=source.replace('#include "arm_motion_boundary.h"\n','')
        config=calibrate(dict(fixture(),sampled_pixel_hull=[[300,180],[340,180],[340,220],[300,220]],full_frame_fit=True))
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            (folder/'raw_height_config.h').write_text(header(config))
            code='#include <stdint.h>\n#include <assert.h>\n'+source
            code+='\nint main(void){float p,y,l; assert(raw_height_solve(350,200,&p,&y,&l));'
            code+='assert(!raw_height_solve(640,200,&p,&y,&l));return 0;}\n'
            (folder/'test.c').write_text(code)
            subprocess.run(['gcc','-std=c99','-Wall','-Werror',str(folder/'test.c'),'-lm','-o',str(folder/'test.exe')],check=True)
            subprocess.run([str(folder/'test.exe')],check=True)

    def test_target_requires_stability_and_requested_color(self):
        import time
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run_height_grasp_target')
        # A fleeting first sighting must not pin the search to its old pixel.
        # The requested colour may reappear over ten seconds later elsewhere.
        sent=[]; frames=iter(range(35))
        seconds=__import__('itertools').count()
        scope=dict(np=np,time=SimpleNamespace(monotonic=lambda:next(seconds)),
                   cv2=SimpleNamespace(initUndistortRectifyMap=lambda *args:(None,None),
                                       remap=lambda frame,*args:frame,CV_16SC2=0,INTER_LINEAR=1),
                   cap=object(),prepare_raw_camera=lambda:None,
                   read_raw_frame=lambda c:next(frames),MSG_POSITION=80,
                   material_top_circles=lambda f,r,allow_black=False,**kwargs:
                       ([dict(color='2',u=350 if f==0 else 400,v=200,quality=.9)]
                        if f==0 or f>=31 else [])+
                       [dict(color='1',u=10,v=10,quality=1)],
                   select_top_candidate=lambda rows,config:max(rows,key=lambda row:row['quality']),
                   candidate_region_is_full=lambda *args:True,color_mask=None,
                   load_height_vision_config=lambda:{'mapping_source':'measured_plane','camera_matrix':[[1,0,0],[0,1,0],[0,0,1]],'distortion':[0,0,0,0,0]},
                   resolve_height_grasp=lambda c,color,h:140 if h==140 else self.fail('height not passed'),
                   solve_height_grasp=lambda c,u,v,height=None,input_undistorted=False:
                       {'x_mm':10,'y_mm':20,'push_mm':100,'yaw_deg':180,'lift_mm':37},
                   compensated_pose=lambda c,u,v,height_mm,input_undistorted=False:{'x_mm':10,'y_mm':20,'push_mm':100,'yaw_deg':180,'lift_mm':37,'correction_x_mm':0,'correction_y_mm':0},
                   center_bias=lambda c,color,u,v:(0,0),
                   pixel_at_reference_height=lambda c,u,v,h:(u+1,v+2),
                   send_data=lambda *args:sent.append(args))
        add_target_search_stubs(scope)
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<target>','exec'),scope)
        scope['run_height_grasp_target']('2',140)
        self.assertEqual(sent,[('0401020220',80)])

    def test_black_target_enables_black_top_detection(self):
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run_height_grasp_target')
        seen=[];sent=[]
        scope=dict(np=np,time=__import__('time'),
                   cv2=SimpleNamespace(initUndistortRectifyMap=lambda *args:(None,None),
                                       remap=lambda frame,*args:frame,CV_16SC2=0,INTER_LINEAR=1),
                   cap=object(),prepare_raw_camera=lambda:None,
                   read_raw_frame=lambda c:object(),MSG_POSITION=80,
                   material_top_circles=lambda f,r,allow_black=False,**kwargs:
                       (seen.append(allow_black) or [dict(color='5',u=350,v=200,quality=.9)]),
                   select_top_candidate=lambda rows,config:max(rows,key=lambda row:row['quality']),
                   candidate_region_is_full=lambda *args:True,color_mask=None,
                   load_height_vision_config=lambda:{'mapping_source':'measured_plane','camera_matrix':[[1,0,0],[0,1,0],[0,0,1]],'distortion':[0,0,0,0,0]},
                   resolve_height_grasp=lambda c,color,h:140,
                   solve_height_grasp=lambda c,u,v,height=None,input_undistorted=False:
                       {'x_mm':10,'y_mm':20,'push_mm':100,'yaw_deg':180,'lift_mm':37},
                   compensated_pose=lambda c,u,v,height_mm,input_undistorted=False:{'x_mm':10,'y_mm':20,'push_mm':100,'yaw_deg':180,'lift_mm':37,'correction_x_mm':0,'correction_y_mm':0},
                   center_bias=lambda c,color,u,v:(0,0),
                   pixel_at_reference_height=lambda c,u,v,h:(u+1,v+2),
                   send_data=lambda *args:sent.append(args))
        add_target_search_stubs(scope)
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<target>','exec'),scope)
        scope['run_height_grasp_target']('5')
        self.assertEqual(seen,[True]*2)
        self.assertEqual(sent,[('0351020250',80)])

    def test_edge_encoded_pixel_waits_for_a_valid_target_without_clipping(self):
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run_height_grasp_target')
        seen=[];sent=[]
        projections=iter([(-3,100),(351,202)])
        scope=dict(np=np,time=__import__('time'),
                   cv2=SimpleNamespace(initUndistortRectifyMap=lambda *args:(None,None),
                                       remap=lambda frame,*args:frame,CV_16SC2=0,INTER_LINEAR=1),
                   cap=object(),prepare_raw_camera=lambda:None,
                   read_raw_frame=lambda c:object(),MSG_POSITION=80,
                   material_top_circles=lambda f,r,allow_black=False,**kwargs:
                       (seen.append(allow_black) or [dict(color='5',u=350,v=200,quality=.9)]),
                   select_top_candidate=lambda rows,config:max(rows,key=lambda row:row['quality']),
                   candidate_region_is_full=lambda *args:True,color_mask=None,
                   load_height_vision_config=lambda:{'mapping_source':'measured_plane','camera_matrix':[[1,0,0],[0,1,0],[0,0,1]],'distortion':[0,0,0,0,0]},
                   resolve_height_grasp=lambda c,color,h:140,
                   solve_height_grasp=lambda c,u,v,height=None,input_undistorted=False:
                       {'x_mm':10,'y_mm':20,'push_mm':100,'yaw_deg':180,'lift_mm':37},
                   compensated_pose=lambda c,u,v,height_mm,input_undistorted=False:{'x_mm':10,'y_mm':20,'push_mm':100,'yaw_deg':180,'lift_mm':37,'correction_x_mm':0,'correction_y_mm':0},
                   center_bias=lambda c,color,u,v:(0,0),
                   pixel_at_reference_height=lambda c,u,v,h:next(projections),
                   send_data=lambda *args:sent.append(args))
        add_target_search_stubs(scope)
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<target>','exec'),scope)
        scope['run_height_grasp_target']('5')
        self.assertEqual(seen,[True]*4)
        self.assertEqual(sent,[('0351020250',80)])

    def test_fine_compensation_reports_distance_as_retryable(self):
        c=calibrate(fixture())
        with mock.patch('height_grasp.fine_offset',return_value=(0,20)):
            with self.assertRaises(GraspDistanceError):
                compensated_pose(c,319.5,239.5,100)

    def test_distance_retry_reacquires_a_moved_target_before_sending(self):
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run_height_grasp_target')
        pose=dict(x_mm=10,y_mm=20,push_mm=100,yaw_deg=180,lift_mm=45)
        for stage in ('initial','rounded'):
            with self.subTest(stage=stage):
                detector=mock.Mock(side_effect=[[dict(color='5',u=u,v=200,r=36,quality=.9)]
                                               for u in (350,350,450,450)])
                desired=dict(pose,correction_x_mm=0,correction_y_mm=0)
                mapping=mock.Mock(side_effect=[GraspDistanceError('推出202.5'),desired] if stage=='initial'
                                  else [desired,desired])
                encoded=mock.Mock(side_effect=[GraspDistanceError('推出190.1'),pose] if stage=='rounded'
                                  else [pose])
                sent=[]
                scope=dict(np=np,time=__import__('time'),GraspDistanceError=GraspDistanceError,
                    cv2=SimpleNamespace(remap=lambda frame,*args:frame,INTER_LINEAR=1),
                    cap=object(),prepare_raw_camera=lambda:None,read_raw_frame=lambda c:object(),
                    material_top_circles=detector,color_mask=None,
                    select_top_candidate=lambda rows,config:rows[0],candidate_region_is_full=lambda *args:True,
                    load_height_vision_config=lambda:dict(camera_matrix=np.eye(3),distortion=[0]*5),
                    resolve_height_grasp=lambda *args:140,center_bias=lambda *args:(0,0),
                    compensated_pose=mapping,solve_height_grasp=encoded,
                    pixel_at_reference_height=lambda c,u,v,h:(u,v),
                    MSG_POSITION=80,send_data=lambda *args:sent.append(args))
                add_target_search_stubs(scope)
                exec(compile(ast.Module(body=[node],type_ignores=[]),'<target>','exec'),scope)
                scope['run_height_grasp_target']('5')
                self.assertEqual(detector.call_count,4)
                self.assertEqual(sent,[('0450020050',80)])

    def test_confirmed_circle_bias_changes_only_outgoing_visual_pixel(self):
        import time
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run_height_grasp_target')
        sent=[];solved=[];undistorted=[]
        scope=dict(np=np,time=time,
                   cv2=SimpleNamespace(initUndistortRectifyMap=lambda *args:(None,None),
                                       remap=lambda frame,*args:(undistorted.append(frame) or frame),
                                       CV_16SC2=0,INTER_LINEAR=1),
                   cap=object(),prepare_raw_camera=lambda:None,
                   read_raw_frame=lambda c:object(),MSG_POSITION=80,
                   material_top_circles=lambda frame,r,allow_black=False,**kwargs:
                       [dict(color='2',u=350,v=200,quality=.9)],
                   select_top_candidate=lambda rows,config:max(rows,key=lambda row:row['quality']),
                   candidate_region_is_full=lambda *args:True,color_mask=None,
                   load_height_vision_config=lambda:{'mapping_source':'measured_plane','camera_matrix':[[1,0,0],[0,1,0],[0,0,1]],'distortion':[0,0,0,0,0]},
                   resolve_height_grasp=lambda c,color,height:140,
                   center_bias=lambda c,color,u,v:(2,-1),
                   compensated_pose=lambda c,u,v,height_mm,input_undistorted=False:
                       (solved.append((u,v,input_undistorted)) or
                        dict(x_mm=10,y_mm=20,push_mm=100,yaw_deg=180,lift_mm=37,
                             correction_x_mm=0,correction_y_mm=0)),
                   pixel_at_reference_height=lambda c,u,v,h:(u+1,v+2),
                   solve_height_grasp=lambda c,u,v,height=None,input_undistorted=False:
                       dict(x_mm=10,y_mm=20,push_mm=100,yaw_deg=180,lift_mm=37),
                   send_data=lambda *args:sent.append(args))
        add_target_search_stubs(scope)
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<target>','exec'),scope)
        scope['run_height_grasp_target']('2',140)
        self.assertEqual(len(undistorted),2)
        self.assertEqual(solved,[(352,199,True)])
        self.assertEqual(sent,[('0353020120',80)])

    def test_station_reuses_material_camera_for_fine_alignment(self):
        from types import SimpleNamespace
        import time
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        nodes=[n for n in tree.body if isinstance(n,ast.FunctionDef) and
               n.name in ('station_view','run_station_center')]
        class Capture:
            def __init__(self): self.opened=True
            def isOpened(self): return self.opened
            def release(self): self.opened=False
            def read(self): return True,SimpleNamespace(shape=(1,1,3))
        raw,ring=Capture(),Capture()
        sent=[]
        scope=dict(cap=raw,cap2=ring,np=np,time=time,
                   os=SimpleNamespace(getenv=lambda key,default=None:'csi:0'),
                   RecognitionError=RuntimeError,prepare_raw_camera=lambda:None,
                   MSG_ERROR=ord('E'),
                   send_data=lambda *args:sent.append(args),
                   open_camera=lambda *args,**kwargs:self.fail('fine alignment reopened camera'),
                   cv2=SimpleNamespace(CAP_V4L2=200,error=RuntimeError),
                   load_station_target=lambda:(340,140),
                   load_height_vision_config=lambda:dict(camera_matrix=[],distortion=[]),
                   station_undistort=lambda frame,*args:frame)
        exec(compile(ast.Module(body=nodes,type_ignores=[]),'<station>','exec'),scope)
        self.assertFalse(scope['run_station_center']('fine'))
        self.assertTrue(raw.opened)
        self.assertFalse(ring.opened)
        self.assertIs(scope['cap2'],raw)
        self.assertEqual(sent,[('STATION SIZE',ord('E'))])


if __name__=='__main__': unittest.main()
