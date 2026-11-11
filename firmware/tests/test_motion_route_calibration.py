"""路线尺寸清单与真实标定运行器的离线回归，不连接硬件。"""
import ast
from pathlib import Path
import subprocess
import tempfile
from build_profile import profile_flags

ROOT=Path(__file__).resolve().parents[2]
# 复用已有运行器桩和故障用例，但不导入会立即执行整套旧测试的模块。
tree=ast.parse((ROOT/'firmware/tests/test_motion_calibration.py').read_text(encoding='utf8'))
source=next(ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign)
            and any(isinstance(t,ast.Name) and t.id=='source' for t in n.targets))
source=source.replace('speed==MOTION_CALIBRATION_SPEED','speed==step.speed')
source=source.replace('float leg=MOTION_CALIBRATION_CURVE_STRAIGHT_MM+route_smooth_extent(150);',
    'float leg=step.entry_mm+route_smooth_extent(150);')
source=source.replace('step.drive*step.turn*leg','step.drive*step.turn*(step.exit_mm+route_smooth_extent(150))')
source=source.replace('int main(void){','int main(void){ prepare_expected();',1)
expected=r'''
typedef struct {unsigned case_id,repeat;int curve;unsigned direction;float forward,lateral;int drive,turn;} ExpectedCase;
#if MOTION_CALIBRATION_ITEM == 0
static ExpectedCase expected_cases[120];
#elif MOTION_CALIBRATION_ITEM == 1
static ExpectedCase expected_cases[48];
#else
static ExpectedCase expected_cases[72];
#endif
static void prepare_expected(void) {
    unsigned n=0;
    float extent=route_smooth_extent(150);
    float lines[]={950-extent,930-extent,1350-extent,905-extent,850-extent,1835-extent,950,850,1800};
    float spans[6][2]={{950,930},{1350,930},{905,850},{950,905},{850,1835},{950,1835}};
    for(unsigned rep=1;rep<=2;rep++) {
        unsigned id=0;
        if(MOTION_CALIBRATION_ITEM!=1)for(unsigned g=0;g<sizeof(lines)/sizeof(lines[0]);g++)for(unsigned d=0;d<4;d++) {
            ExpectedCase *e=&expected_cases[n++];
            e->case_id=++id;e->repeat=rep;e->direction=d+1;e->drive=1;
            e->forward=d<2?(d==0?1:-1)*lines[g]:0;
            e->lateral=d>=2?(d==2?-1:1)*lines[g]:0;
        }
        if(MOTION_CALIBRATION_ITEM!=2)for(unsigned g=0;g<6;g++)for(unsigned d=0;d<4;d++) {
            ExpectedCase *e=&expected_cases[n++];MotionCalibrationStep step;
            e->case_id=++id;e->repeat=rep;e->direction=d+1;e->drive=d<2?1:-1;e->turn=d%2?-1:1;e->curve=1;
            assert(motion_calibration_step(n-1,&step));
            assert(fabsf(step.entry_mm+extent-spans[g][0])<.001f);
            assert(fabsf(step.exit_mm+extent-spans[g][1])<.001f);
            assert(step.speed==NAV_ROUTE_SPEED);
            RoutePathPoint p[3];float f,l;RoutePathProfile path;RouteFeedProfile feed;
            assert(motion_calibration_curve(&step,0,p,&f,&l));
            assert(route_path_build(&path,p,3,150));
            route_path_upgrade_motion_adjusted(&path,step.drive,0,0,0,0,0);
            assert(fabsf(path.parts[0].length-step.entry_mm)<.001f);
            assert(fabsf(path.parts[2].length-step.exit_mm)<.001f);
            assert(route_feed_build_scan_corner_soft(&feed,&path,step.speed,NAV_CURVE_SPEED,
                NAV_ROUTE_RAMP_MS,0,NAV_CENTER_CURVE_SPEED,0,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS,
                NAV_CENTER_CURVE_BRAKE_MS,NAV_CENTER_CURVE_RAMP_MS));
            assert(feed.total_ms>0);
        }
    }
    assert(n==sizeof(expected_cases)/sizeof(expected_cases[0]));
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
    p=Path(folder); c=p/'route_cal.c';exe=p/'route_cal.exe'
    c.write_text(source.replace('/* EXPECTED_CASES */',expected),encoding='utf8')
    for action in (15,16,17):
        flags=profile_flags(p,MOTION_CALIBRATION_ACTION=action,MOTION_CALIBRATION_REPEATS=2)
        subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function',
            '-Ifirmware/app','-Ifirmware/drivers/board',*flags,str(c),'-lm','-o',str(exe)],cwd=ROOT,check=True)
        subprocess.run([str(exe)],check=True)
    c.write_text(r'''
#include <assert.h>
#include "motion_calibration_plan.h"
int main(void) {
    MotionCalibrationStep step;
    assert(motion_calibration_count() == 1);
    assert(motion_calibration_step(0, &step));
    assert(step.id == 1 && step.case_id == MOTION_ROUTE_TURN_CASE && step.repeat == 1);
    assert(step.curve && step.turn == -1);
    RoutePathPoint points[3];
    float forward, right;
    assert(motion_calibration_curve(&step, 0, points, &forward, &right));
    assert(fabsf(forward - (MOTION_ROUTE_TURN_CASE == 2 ? 950 : -950)) < .01f);
    assert(fabsf(right - (MOTION_ROUTE_TURN_CASE == 2 ? -930 : 1835)) < .01f);
    assert(!motion_calibration_step(1, &step));
}
''',encoding='utf8')
    for case in (2, 24):
        flags=profile_flags(p,MOTION_CALIBRATION_ACTION=16,MOTION_ROUTE_TURN_CASE=case)
        subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function',
            '-Ifirmware/app','-Ifirmware/drivers/board',*flags,str(c),'-lm','-o',str(exe)],cwd=ROOT,check=True)
        subprocess.run([str(exe)],check=True)
print('PASS single turn firmware: one step, stable case number, expected endpoint')
print('PASS route catalogue: unequal legs, all four turn directions, line lengths, repeat ordering, manual starts and five fault cases')
