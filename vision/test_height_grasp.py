from source_for_tests import read_main, read_inline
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
from height_grasp import fine_grid_plan


def add_target_search_stubs(scope):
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
        with self.assertRaisesRegex(ValueError,'190'):
            solve(c,319.5,((191-100)/200)*479,height=0)
        self.assertIn('RH_PUSH_MAX_MM 190.0f',header(c))
    def test_raw_flow_waits_and_does_not_move_chassis(self):
        root=Path(__file__).resolve().parents[1]
        source=read_inline(root/'firmware/app/main.c','raw_height_grasp.h')
        self.assertNotIn('move_all1(',source)
        self.assertNotIn('nav_camera_adjust',source)
        main=read_main(root/'firmware/app/main.c')
        start=main.index('uint8_t collect_batch(',main.index('/* INLINE_BEGIN raw_height_grasp.h */'))
        self.assertIn('returnraw_height_collect(batch,plan,stats);', ''.join(main[start:main.index("\n}",start)+2].split()))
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
        src=read_inline(root/'firmware/app/main.c','raw_height_grasp.h')
        src=src[:src.index('static uint8_t raw_height_wait_prefetched')]+'\n#endif\n'
        src='#include "raw_height_config.h"\n'+src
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
        source=read_inline(root/'firmware/app/main.c','raw_height_grasp.h')
        source=source[:source.index('static uint8_t raw_height_wait_prefetched')]+'\n#endif\n'
        source='#include "raw_height_config.h"\n'+source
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
        from unittest.mock import patch
        tree=ast.parse(Path(__file__).with_name('vision_targets.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run_height_grasp_target')
        # A fleeting first sighting must not pin the search to its old pixel.
        # The requested colour may reappear over ten seconds later elsewhere.
        sent=[]; frames=iter(range(35))
        seconds=__import__('itertools').count(step=.05)
        scope=dict(np=np,RecognitionError=RuntimeError,time=SimpleNamespace(monotonic=lambda:next(seconds)),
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
        with patch('raw_color_first.RAW_CENTER_FALLBACK_ENABLED', 0):
            scope['run_height_grasp_target'](SimpleNamespace(material=lambda:scope['cap']), scope['send_data'], '2',140)
        self.assertEqual(sent,[('0401020220',80)])
        # A new request past its deadline must fail without sending a fake center.
        sent.clear();ticks=iter((0.,21.))
        scope['time']=SimpleNamespace(monotonic=lambda:next(ticks))
        with self.assertRaisesRegex(RuntimeError,'RAW TARGET TIMEOUT'):
            scope['run_height_grasp_target'](SimpleNamespace(material=lambda:scope['cap']),scope['send_data'],'2',140)
        self.assertEqual(sent,[])


    def test_black_target_enables_black_top_detection(self):
        tree=ast.parse(Path(__file__).with_name('vision_targets.py').read_text(encoding='utf-8'))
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
        scope['run_height_grasp_target'](SimpleNamespace(material=lambda:scope['cap']), scope['send_data'], '5')
        self.assertEqual(seen,[True]*2)
        self.assertEqual(sent,[('0351020250',80)])

    def test_confirmed_circle_bias_changes_only_outgoing_visual_pixel(self):
        import time
        tree=ast.parse(Path(__file__).with_name('vision_targets.py').read_text(encoding='utf-8'))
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
        scope['run_height_grasp_target'](SimpleNamespace(material=lambda:scope['cap']), scope['send_data'], '2',140)
        self.assertEqual(len(undistorted),2)
        self.assertEqual(solved,[(352,199,True)])
        self.assertEqual(sent,[('0353020120',80)])

    def test_station_reuses_material_camera_for_fine_alignment(self):
        from types import SimpleNamespace
        import time
        tree=ast.parse(Path(__file__).with_name('vision_targets.py').read_text(encoding='utf-8'))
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
        self.assertFalse(scope['run_station_center'](SimpleNamespace(ring=lambda size:raw), scope['send_data'], 'fine'))
        self.assertTrue(raw.opened)
        self.assertEqual(sent,[('STATION SIZE',ord('E'))])


if __name__=='__main__': unittest.main()
