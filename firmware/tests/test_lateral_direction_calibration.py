"""运行真实定距入口，检查左右实测修正只应用一次且不影响双轴与前后。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function

root = Path(__file__).resolve().parents[2]
pid = (root / 'firmware/drivers/board/pid.c').read_text(encoding='utf8')
source = r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include "car_xy_scale.h"
#define NAV_FORWARD_DISTANCE_SCALE 2.5
#define NAV_LATERAL_DISTANCE_SCALE 2.5
#define NAV_ROUTE_RAMP_MS 1000
#define NAV_ROUTE_BRAKE_MS 1000
#define NAV_HEADING_CONTROL_PERIOD_MS 20
typedef struct { unsigned ramp_ms,brake_ms,total_ms; float speed_scale; } TranslationProfile;
static unsigned route_ramp_ms,route_brake_ms;
static void (*pid_overlap_work)(void);
static double expected_f,expected_l;
static float requested_ms;
static int translation_profile_build(TranslationProfile*p,float ms,unsigned r,unsigned b,unsigned tick){
    assert(r==1000 && b==1000 && tick==20);requested_ms=ms;
    p->ramp_ms=r;p->brake_ms=b;p->total_ms=(unsigned)ceilf(ms);p->speed_scale=.8f;return 1;
}
static void change_A(int a){assert(a==0);}
static int PID_move(float lateral,float forward,int w,unsigned ms,float yaw,int mode){
    assert(w==0 && yaw==30 && mode==1 && ms>0);
    /* 入口计算的距离与两轴速度必须共用同一修正，不能只改终点或限速。 */
    assert(fabs(forward*requested_ms/80/.8-expected_f*2.5)<.005);
    assert(fabs(lateral*requested_ms/80/.8-expected_l*2.5)<.005);return 1;
}
'''
source += c_function(pid, 'PID_car_move_distance_profile')
source += c_function(pid, 'PID_car_move_distance_with_work')
source += r'''
static void check(float f,float l,double corrected){
    expected_f=f;expected_l=corrected;
    PID_car_move_distance_with_work(f,l,30,200,0);
    assert(!route_ramp_ms && !route_brake_ms);
}
int main(void){
    check(0,-1600,-1600*1600.0/1595);
    check(0,1600,1600*1600.0/1605);
    check(1600,0,0);check(-1600,0,0);
    check(800,-400,-400);check(-800,400,400);
    check(0,-400,-400*1600.0/1595);check(0,800,800*1600.0/1605);
    assert(car_straight_lateral_distance(0,0)==0);
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as d:
    c=Path(d)/'direction.c';exe=Path(d)/'direction.exe';c.write_text(source,encoding='utf8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I'+str(root/'firmware/drivers/motor'),str(c),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('左右1600mm、短距离、前后与双轴隔离：真实定距入口通过')
