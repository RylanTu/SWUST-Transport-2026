"""验证真实定距入口、控制周期积分与轮目标：短段、低速也缓启停且不损失距离。"""
from pathlib import Path
import subprocess, tempfile
ROOT=Path(__file__).resolve().parents[2]
fixture=(ROOT/'firmware/tests/chassis_position_stream_test.c').read_text()
fixture=fixture[:fixture.index('int main(void)')].replace('"../app/', '"').replace('"../drivers/board/', '"')
pid=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
a=pid.index('void PID_car_move_distance_profile(')
function=pid[a:pid.index('void PID_car_move_distance(',a)]
# 直接执行生产控制周期的缓启停分支，避免用测试副本掩盖末周期缩放问题。
start=pid.index('                float before=route_stop_progress_ms',pid.index('} else if (route_ramp_ms != 0)'))
end=pid.index('\n\t\t\t} else {',start)
ramp=pid[start:end]
harness=r'''
#define plan_tick_ms motion_tick_ms
static unsigned common_active;

#include "translation_profile.h"
#include "route_curve_profile.h"
static uint32_t route_ramp_ms,route_brake_ms;
static void (*pid_overlap_work)(void);
static float captured_x,captured_y;
static float vx,vy,first_speed,last_speed,peak_speed;
static unsigned real_time,delay_time,calls;
static unsigned motion_tick_ms=NAV_HEADING_CONTROL_PERIOD_MS;
static void navigation_wheel_output(float x,float y,float w){
 float magnitude=hypotf(x,y);
 if(real_time==0)first_speed=magnitude;
 last_speed=magnitude;peak_speed=fmaxf(peak_speed,magnitude);
 chassis_stream_output(x,y,w,real_time,delay_time,0,0,0);
}
static void ramp_tick(void){
 struct { float output; } control={0},*pid=&control;
'''+ramp+r'''
}
static void change_A(int a){assert(a==0);}
static void PID_move(float x,float y,int w,uint32_t ms,float angle,int mode){
 assert(w==0 && angle==0 && mode==1);
 assert(route_ramp_ms>=4*motion_tick_ms && route_brake_ms>=4*motion_tick_ms);
 assert(ms>=route_ramp_ms+route_brake_ms);
 calls++;vx=x;vy=y;delay_time=ms;peak_speed=0;
 captured_x=x;captured_y=y;
 memset(actual,0,sizeof(actual));
 assert(chassis_stream_begin());
 for(real_time=0;real_time<ms;real_time+=motion_tick_ms)ramp_tick();
 assert(first_speed<peak_speed && last_speed<peak_speed);
 assert(peak_speed<=hypotf(x,y)*1.00001f);
}
'''
suite=r'''
static void check(float x,float y,float speed){
 PID_car_move_distance_with_work(x,y,0,speed,0);
 assert(!route_ramp_ms && !route_brake_ms);
 assert(x==0 || captured_y!=0);assert(y==0 || captured_x!=0);
 double f=(stream_travel[0]+stream_travel[1])/2/CAR_Y_PULSES_PER_MM;
 double l=(stream_travel[0]-stream_travel[1])/2/CAR_X_PULSES_PER_MM;
 double expected_l=y;
 if(x==0 && y<0)expected_l=y*1600.0/1595.0;
 if(x==0 && y>0)expected_l=y*1600.0/1605.0;
 assert(fabs(f-x)<.01 && fabs(l-expected_l)<.01);
 for(unsigned k=0;k<4;k++)
  assert(fabs(stream_sign[k]*stream_last[k]-stream_travel[k])<=.501);
}
int main(void){
 TranslationProfile profile;
 /* 用速度/时间检验加减速度约束，不能只把短段硬拉到最大速度。 */
 double times[]={.001,1,25,100,199.5,749.99,750,1600,1600.73};
 for(unsigned i=0;i<sizeof(times)/sizeof(times[0]);i++){
  assert(translation_profile_build(&profile,times[i],900,600,motion_tick_ms));
  assert(profile.speed_scale>0 && profile.speed_scale<=1);
  assert(profile.speed_scale/profile.ramp_ms<=1.0/900+1e-6);
  assert(profile.speed_scale/profile.brake_ms<=1.0/600+1e-6);
  double integral=(profile.total_ms-(profile.ramp_ms+profile.brake_ms)/2.0)*profile.speed_scale;
  assert(fabs(integral-times[i])<.001);
 }
 assert(!translation_profile_build(&profile,NAN,900,600,motion_tick_ms));
 assert(!translation_profile_build(&profile,0,900,600,motion_tick_ms));
 assert(!translation_profile_build(&profile,1e30,900,600,motion_tick_ms));
 float distances[]={.01f,1,5,30,100,199,200,201,1600,1600.73f};
 float speeds[]={25,55,70,200};
 for(unsigned s=0;s<4;s++){
  for(unsigned i=0;i<sizeof(distances)/sizeof(distances[0]);i++){
   float d=distances[i];check(d,0,speeds[s]);check(-d,0,speeds[s]);
   check(0,d,speeds[s]);check(0,-d,speeds[s]);
  }
  for(int sx=-1;sx<=1;sx+=2)for(int sy=-1;sy<=1;sy+=2)for(int swap=0;swap<2;swap++)
   check(sx*(swap?100:1),sy*(swap?1:100),speeds[s]);
 }
 /* 视觉独立曲线仍积分到相同目标；随后普通入口继续使用道路曲线。 */
 PID_car_move_distance_profile(7,.25f,0,60,0,400,800);
 assert(!route_ramp_ms && !route_brake_ms);
 assert(fabs((stream_travel[0]+stream_travel[1])/2/CAR_Y_PULSES_PER_MM-7)<.01);
 assert(fabs((stream_travel[0]-stream_travel[1])/2/CAR_X_PULSES_PER_MM-.25)<.01);
 check(1600,0,200);
 unsigned completed=calls;
 PID_car_move_distance_with_work(0,0,0,200,0);
 PID_car_move_distance_with_work(100,0,0,0,0);
 PID_car_move_distance_with_work(NAN,0,0,200,0);
 PID_car_move_distance_with_work(100,0,0,NAN,0);
 assert(calls==completed && !route_ramp_ms && !route_brake_ms);
 assert(chassis_stream_begin());
 chassis_stream_output(0,100,0,0,10,0,0,0);
 assert(fabs(stream_travel[0]/CAR_Y_PULSES_PER_MM-5)<.0001);
 printf("%u translations: smooth start/stop, signed axes, distance integral and fractional tail passed (tick %u ms)\n",calls,motion_tick_ms);
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 c=Path(d)/'precision.c'; c.write_text(fixture+harness+function+suite)
 for tick in (20,25,50):
  exe=Path(d)/'precision.exe'
  subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-sign-compare',f'-DNAV_HEADING_CONTROL_PERIOD_MS={tick}','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)

