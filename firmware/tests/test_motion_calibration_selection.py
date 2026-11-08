"""离线编译真实动作计划，检查单编号入口；不连接硬件。"""
from pathlib import Path
import subprocess
import tempfile
from build_profile import profile_flags

ROOT = Path(__file__).resolve().parents[2]
SOURCE = r'''
#include <assert.h>
#include "motion_calibration_plan.h"
int main(void) {
    unsigned action=MOTION_CALIBRATION_ACTION;
    unsigned counts[]={0,1,1,1,1,1,1,1,1,8,2,3,3,3,3};
    MotionCalibrationStep step;
    if (action == 19) {
        const float distances[] = {400, 400, 800, 800};
        assert(motion_calibration_count() == 4);
        for (unsigned i = 0; i < 4; i++) {
            assert(motion_calibration_step(i, &step));
            assert(!step.curve && step.forward_mm == distances[i] && step.lateral_mm == 0);
            assert(step.repeat == i % 2 + 1);
        }
        assert(!motion_calibration_step(4, &step));
        return 0;
    }
    if (action == 20) {
        assert(motion_calibration_count() == 6);
        for (unsigned i = 0; i < 6; i++) {
            float distance = i < 3 ? 400 : 800;
            assert(motion_calibration_step(i, &step));
            assert(!step.curve && step.repeat == 1);
            assert(step.forward_mm == (i % 3 == 0 ? -distance : 0));
            assert(step.lateral_mm == (i % 3 == 0 ? 0 : i % 3 == 1 ? -distance : distance));
        }
        assert(!motion_calibration_step(6, &step));
        return 0;
    }
    assert(motion_calibration_count()==counts[action]);
    for(unsigned i=0;i<counts[action];i++) {
        unsigned direction=0;int curve=0;
        assert(motion_calibration_step(i,&step));
        if(action>=1 && action<=8) {direction=(action-1)%4+1;curve=action>=5;}
        else if(action==9) {direction=i%4+1;curve=i>=4;}
        else if(action==10) direction=i+3;
        else direction=action-10;
        assert(step.direction==direction && step.curve==curve);
        if(curve) {
            RoutePathPoint points[3];float f,r;
            assert(step.drive==(direction>=3?-1:1));
            assert(step.turn==(direction%2?1:-1));
            assert(motion_calibration_curve(&step,0,points,&f,&r));
            float leg=1400+route_smooth_extent(150);
            assert(fabsf(f-step.drive*leg)<.01f);
            assert(fabsf(r-step.drive*step.turn*leg)<.01f);
        } else {
            float length=action>=11?(i==0?400:i==1?800:1600):1600;
            assert(fabsf(step.forward_mm)+fabsf(step.lateral_mm)==length);
        }
    }
    assert(!motion_calibration_step(counts[action],&step));
    assert(fabs(CAR_Y_PULSES_PER_MM-10.27631431)<.00001);
    assert(fabs(CAR_X_PULSES_PER_MM-11.23963184)<.00001);
    return 0;
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
    p=Path(folder); c=p/'selection.c'; exe=p/'selection.exe'
    c.write_text(SOURCE,encoding='utf8')
    base=['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function',
          '-Ifirmware/app','-Ifirmware/drivers/board']
    for action in (*range(15), 19, 20):
        flags=profile_flags(p,MOTION_CALIBRATION_ACTION=action)
        subprocess.run(base+flags+[str(c),'-lm','-o',str(exe)],check=True,cwd=ROOT)
        subprocess.run([str(exe)],check=True)
    for action in (-1,21,254,256):
        flags=profile_flags(p,MOTION_CALIBRATION_ACTION=action)
        result=subprocess.run(base+flags+['-fsyntax-only',str(c)],cwd=ROOT,capture_output=True)
        assert result.returncode!=0,action
print('PASS actions 0..14 and 19..20: directions, distances, repeats, and invalid selections')
