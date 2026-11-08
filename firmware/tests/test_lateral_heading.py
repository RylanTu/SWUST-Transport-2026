"""离线执行实际航向输出函数，验证纯横移参数与其他动作隔离。"""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
from source_for_tests import c_function
source=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf8')
fn=c_function(source,'translation_heading_output')
harness=r'''
#include <assert.h>
#include <stdio.h>
#include "heading_pd.h"
#include "route_path_profile.h"
static RoutePathProfile route_path;
static int center_cross_heading,route_path_active,route_curve_active,route_path_face_heading;
static float vx,vy,targetValue,translation_pd_target,translation_heading_integral;
static HeadingPD translation_pd;
static struct {float kp,kd,maxOutput;} heading_pid;
'''+fn+r'''
static void check(float x,float y,int path,int curve,float expected){
 vx=x;vy=y;route_path_active=path;route_curve_active=curve;
 heading_pd_reset(&translation_pd,1);
 assert(fabsf(translation_heading_output(1,20)-expected)<1e-5f);
 assert(translation_heading_integral==0);
}
int main(void){
 heading_pid.kp=NAV_HEADING_KP;heading_pid.kd=NAV_HEADING_KD;
 heading_pid.maxOutput=NAV_HEADING_MAX_OUTPUT;
 check(100,0,0,0,NAV_LATERAL_HEADING_KP);
 check(-100,0,0,0,NAV_LATERAL_HEADING_KP);
 check(0,100,0,0,NAV_HEADING_KP);check(0,-100,0,0,NAV_HEADING_KP);
 check(100,.00001f,0,0,NAV_HEADING_KP);
 check(100,0,1,0,NAV_HEADING_KP);check(100,0,0,1,NAV_HEADING_KP);
 check(0,0,0,0,NAV_HEADING_KP);
 /* 路径入口的vx/vy是占位值：必须按实际路径选择横移P。 */
 route_path.count=1;route_path.parts[0].ay=1;
 check(1,1,1,0,NAV_LATERAL_HEADING_KP);
 route_path.parts[0].ax=1;route_path.parts[0].ay=0;
 check(1,1,1,0,NAV_HEADING_KP);
 route_path.count=0;
 center_cross_heading=1;check(0,100,0,0,NAV_CENTER_HEADING_KP);
 puts("PASS: real heading function, left/right gain, forward/reverse/diagonal/curve isolation, zero I");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 p=Path(d);(p/'test.c').write_text(harness,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(p/'test.c'),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
