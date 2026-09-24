import ast
from pathlib import Path
import subprocess
import tempfile
import unittest
import numpy as np
from height_grasp import calibrate, solve, header


def fixture():
    # Synthetic geometry only; never installed on hardware.
    return dict(corners_xy_mm=[[-100,100],[100,100],[100,300],[-100,300]],
        camera_x_mm=0,camera_y_mm=0,camera_height_mm=400,target_height_mm=100,
        pivot_x_mm=0,pivot_y_mm=0,reach_offset_mm=100,reach_per_push=1,
        yaw_center_deg=180,yaw_sign=1,lift_zero_height_mm=135,lift_per_mm=1,
        push_min_mm=-122,push_max_mm=65,yaw_min_deg=150,yaw_max_deg=210)


class HeightGraspTests(unittest.TestCase):
    def test_raw_flow_waits_and_does_not_move_chassis(self):
        root=Path(__file__).resolve().parents[1]
        source=(root/'firmware/app/raw_height_grasp.h').read_text(encoding='utf-8')
        self.assertNotIn('move_all1(',source)
        self.assertNotIn('nav_camera_adjust',source)
        main=(root/'firmware/app/main.c').read_text(encoding='utf-8')
        start=main.index('static uint8_t collect_batch(',main.index('#include "raw_height_grasp.h"'))
        self.assertIn('return raw_height_collect(batch, plan, stats);',main[start:start+180])
        self.assertIn('nav_camera_adjust(direct_x, direct_y',main)

    def test_height_and_offset_rays(self):
        c=calibrate(fixture())
        self.assertAlmostEqual(solve(c,319.5,239.5)['y_mm'],150)
        self.assertAlmostEqual(solve(c,319.5,239.5)['push_mm'],50)
        self.assertAlmostEqual(solve(c,319.5,239.5,120)['y_mm'],140)
        self.assertAlmostEqual(solve(c,319.5,239.5)['yaw_deg'],180)

    def test_invalid_and_unreachable(self):
        c=calibrate(fixture())
        for uv in ((0,0),(319,479),(float('nan'),20)):
            with self.assertRaises(ValueError): solve(c,*uv)
        with self.assertRaises(ValueError): solve(c,319,200,400)
        f=fixture();f['push_max_mm']=120
        with self.assertRaises(ValueError): calibrate(f)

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
        src=src[:src.index('static uint8_t raw_height_collect')]+'\n#endif\n'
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

    def test_target_requires_stability_and_requested_color(self):
        import time
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run_height_grasp_target')
        sent=[]; frames=iter([1,2,3,4])
        scope=dict(np=np,time=time,cap=object(),prepare_raw_camera=lambda:None,
                   read_raw_frame=lambda c:next(frames),MSG_POSITION=80,
                   material_top_circles=lambda f,r:[dict(color='2',u=350,v=200,quality=.9),dict(color='1',u=10,v=10,quality=1)],
                   load_height_vision_config=lambda:{'mapping_source':'measured_plane'},
                   solve_height_grasp=lambda c,u,v:{'push_mm':100,'yaw_deg':180,'lift_mm':37},
                   height_vision_pixel=lambda u,v,c:(u,v),
                   send_data=lambda *args:sent.append(args))
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<target>','exec'),scope)
        scope['run_height_grasp_target']('2')
        self.assertEqual(sent,[('0350020020',80)])


if __name__=='__main__': unittest.main()
