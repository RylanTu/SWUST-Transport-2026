from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
harness=r'''
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include <string.h>
#include "servo_motion_profile.h"
static uint32_t clock_ms;
static int mode,cleared,clears,match_stats;
/* IMU stamps use the fine clock. The legacy clock can lag by 19 ms. */
static uint32_t pwm_sample_millis(void) {return clock_ms;}
static uint32_t pwm_millis(void) {return clock_ms/20*20;}
static void delay_ms1(int ms) {clock_ms+=ms;}
static void car_move(int a,int b,int c) {(void)a;(void)b;(void)c;}
static void hmi_show_stats(int *s,const char *t) {(void)s;(void)t;}
static void imu_yaw_sample(float *yaw,uint32_t *seq,uint32_t *stamp) {
 *stamp=mode==2?0:clock_ms;
 *seq=mode==2?0:clock_ms/10+1;
 *yaw=cleared?(mode==3?10:0):(mode==1?clock_ms*.03f:42);
}
#define WIT_HAL_OK 0
static int WHT101_ANGLEZCali(void) {clears++;cleared=1;return mode==4?-1:0;}
#include "start_heading_prepare.h"
static void reset(int m) {mode=m;clock_ms=0;clears=cleared=0;}
int main(void) {
 reset(0);assert(start_heading_prepare() && clears==1 && clock_ms>=700);
 reset(1);assert(!start_heading_prepare() && clears==0);
 reset(2);assert(!start_heading_prepare() && clears==0);
 assert(strcmp(start_heading_failure,"IMU DATA STALE")==0);
 reset(3);assert(!start_heading_prepare() && clears==1);
 reset(4);assert(!start_heading_prepare() && clears==1);
 float previous=0;
 for(int i=0;i<=1000;i++) {
  float p=servo_profile_position(i/1000.0f);
  assert(p>=previous && p<=1);
  assert(p-previous<=.001f/(1-SERVO_RAMP_FRACTION)+.00001f);
  previous=p;
 }
 assert(previous==1);
 assert(servo_profile_duration(90,ARM_SERVO_RATE_DEG_S,100)<400);
 assert(servo_profile_duration(180,ARM_SERVO_RATE_DEG_S,100)<750);
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'test.c';exe=Path(d)/'test.exe';p.write_text(harness)
 subprocess.run(['gcc','-std=c99','-I',str(ROOT/'firmware/app'),str(p),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('Startup yaw: stationary/fresh/clear/failure checks; servo profile bounds passed')

# Route confirmation must finish IMU preparation before acknowledging READY.
app_path=ROOT/'firmware/app/robot_app.c'
startup_path=ROOT/'firmware/app/robot_startup.c'
if not app_path.exists(): app_path=startup_path=ROOT/'firmware/app/main.c'
app=app_path.read_text(encoding='utf-8')
run=app[app.index('void robot_run(void)' if app_path.name=='robot_app.c' else 'int main(void)'):]
assert 'start_heading_prepare()' not in run
startup=startup_path.read_text(encoding='utf-8')
a=startup.index('reply=prestart_receive(&state,&packet);')
b=startup.index('if(state.started) break;',a)
confirm=startup[a:b]
assert confirm.index('packet.kind==1 && state.confirmed') < confirm.index('start_heading_prepare()') < confirm.index('hmi_prestart_reply(&state)')
assert 'state.confirmed=state.valid=nav_mission.valid=0' in confirm
print('Launch order: route calculation, IMU settle/zero, READY; no IMU delay after start')
