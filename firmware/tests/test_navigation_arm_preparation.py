"""实际准备函数的时序回归：虚拟舵机，不连接硬件。"""
from pathlib import Path
import subprocess, tempfile
from source_for_tests import c_function
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/app/main.c').read_text(encoding='utf8')
prefix=r'''#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include "robot_config.h"
enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP};
static int match_stats,phase,prewarm,commands,current_station,nav_arrival_target,nav_arm_prepared,nav_tray_center_stowed;
static float yaw=ARM_HOME_YAW_DEG,push=10,rate;
static unsigned left,elapsed,start_projection_pending,async_commands,tray_ready_commands;
static void hmi_show_stats(void*a,const char*b){}
static void safe_stop(void*a,const char*b){assert(0);}
static void delay_ms1(int ms){elapsed+=ms;if(left)left--;}
static int yuantai_motion_done(void){return left==0;}
static float arm_yaw_estimated_deg(void){return yaw;}
static float arm_push_command_position(void){return push;}
static float arm_lift_command_position(void){return 0;}
static int yaw_window=1,push_window=1;
static uint8_t tray_clearance_pending;
static int PID_arrival_push_ready(void){return push_window;}
static int PID_arrival_straight_ready(void){return yaw_window;}
static int axes_done=1;
static int arm_axes_motion_done(void){return axes_done;}
static int (*poll_work)(void);
static void PID_set_prepare_poll(int (*f)(void)){poll_work=f;}
static void arm_wait_push(void){}
static void arm_wait_lift(void){}
static void Serial_SendByte(char c){assert(c=='p'||c=='w');prewarm=c;}
static void Serial_Printf(const char*f,...){assert(!left);}
static void set_yuantai_rate(float v,float r){
 /* 当前空载联调允许在保持前推位置时转臂。 */
 if(yaw==v)return;
 yaw=v;rate=r;left=3;commands++;
 if(phase==1)assert(prewarm==(v==ARM_FORWARD_YAW_DEG?'p':'w'));
}
static int move_all(float p,int ps,int pa,float l,int ls,int la,float y,int ys){
 assert(!left);assert(y==yaw);assert(l==0);push=p;commands++;return 0;
}
static int move_all1(float p,int ps,int pa,float l,int ls,int la,float y,int ys){
 ++async_commands;return move_all(p,ps,pa,l,ls,la,y,ys);
}
static void set_wukuaipingtai_Angle(float y,float t){assert(y==NAV_TRAY_READY_ANGLE_DEG);tray_ready_commands++;}
static void grip_open_start(void){}
static int wukuaipingtai_motion_done(void){return 1;}
'''
body=r'''
int main(void){
 start_projection_prepare();assert(push==115 && elapsed==1000);
 axes_done=0;start_projection_restore();
 assert(push==ARM_RETRACT_PUSH_MM && yaw==ARM_HOME_YAW_DEG);
 assert(nav_arm_yaw_pending && poll_work && !poll_work());
 axes_done=1;yaw_window=0;assert(poll_work());assert(yaw==ARM_TRAY_YAW_DEG);
 assert(!nav_arm_departure_overlap);
 nav_arm_queue_retracted_yaw(ARM_FORWARD_YAW_DEG,0);
 assert(!poll_work());assert(yaw==ARM_TRAY_YAW_DEG);
 yaw_window=1;assert(poll_work());
 nav_arm_wait_yaw();assert(!left);
 for(int st=ST_RAW;st<=ST_TEMP;st++){
   nav_arm_raw_push_road_allowed=1;push_window=0;
   nav_arm_prepared=0;nav_arm_begin_arrival(st);nav_arm_wait_yaw();
   assert(push==ARM_RETRACT_PUSH_MM);
   if(st==ST_RAW) {
     assert(nav_arm_raw_push_pending && !poll_work()); /* 有后续弯道，不前推。 */
     push_window=1;axes_done=0;assert(!poll_work()); /* 不覆盖未完成的轴。 */
     axes_done=1;assert(poll_work());
     assert(!nav_arm_raw_push_pending && push==RAW_PICK_OBSERVE_PUSH_MM);
     unsigned issued=commands;assert(poll_work());assert(commands==issued);
   }
   push_window=1;nav_arm_station_prepare(st);
   assert(push==(st==ST_RAW?(DYNAMIC_GRASP_ENABLED?RAW_PICK_OBSERVE_PUSH_MM:RAW_DEBUG_READY_PUSH_MM):ARM_RETRACT_PUSH_MM));
   unsigned before=elapsed;nav_arm_travel_prepare();
   assert(push==ARM_RETRACT_PUSH_MM && elapsed==before);
 }
 /* 中心横移收0只在途中生效，粗加工到站必须恢复60度。 */
 nav_tray_center_stowed=1;unsigned before_tray=tray_ready_commands;
 nav_arm_station_prepare(ST_ROUGH);
 assert(!nav_tray_center_stowed && tray_ready_commands==before_tray+1);
 /* 待收臂只交给道路回调，离站准备不得先发一次再被回调覆盖。 */
 tray_clearance_pending=1;unsigned before_async=async_commands;
 nav_arm_travel_prepare();assert(async_commands==before_async);
 tray_clearance_pending=0;
 nav_arm_begin_arrival(ST_START);
 assert(nav_arm_home_push_pending && push==ARM_RETRACT_PUSH_MM);
 assert(!poll_work()); /* 转臂尚未完成，不能提前伸出。 */
 nav_arm_wait_yaw();
 unsigned before_push=elapsed;
 assert(poll_work());
 assert(elapsed==before_push && push==START_PROJECTION_PUSH_MM);
 unsigned before_commands=commands;
 nav_arm_station_prepare(ST_START);
 assert(commands==before_commands && elapsed==before_push);
 assert(push==START_PROJECTION_PUSH_MM && yaw==ARM_HOME_YAW_DEG);
 return 0;
}
'''
code=prefix+"static float nav_arm_pending_yaw; static uint8_t nav_arm_yaw_pending,nav_arm_departure_overlap,nav_arm_home_push_pending,nav_arm_raw_push_pending,nav_arm_raw_push_road_allowed;\n"+''.join(c_function(s,n) for n in ('nav_arm_poll_retracted','nav_arm_queue_retracted_yaw','start_projection_prepare','start_projection_restore','nav_arm_ready_yaw','nav_arm_begin_arrival','nav_arm_wait_yaw','nav_arm_travel_prepare','nav_arm_station_prepare'))+body
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'test.c';exe=Path(d)/'test.exe';c.write_text(code,encoding='utf8')
 subprocess.run(['gcc','-I'+str(ROOT/'firmware/app'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
# 到站统一出口先建立姿态，再允许三圆取坐标；离站先收回再动底盘。
nav=c_function(s,'nav_go_path')
assert nav.index('nav_arm_station_prepare(target)')<nav.index('nav_station_visual_align()')
leave=c_function(s,'nav_leave_station')
assert leave.index('nav_arm_travel_prepare()')<leave.index('PID_car_move_distance')
print('PASS arm station/travel ordering, both rounds, boot angles, preparation before vision')

start=c_function(s,"navigate_start_to_qr")
assert "PID_set_overlap_work(start_projection_restore)" in start
assert "PID_set_departure_parallel();" in start
assert "set_yuantai_rate(ARM_TRAY_YAW_DEG" not in start

# 中心横穿：离站60度命令之后收0度，与横移并行，不等待料盘。
assert nav.index('nav_leave_station();') < nav.index('set_wukuaipingtai_Angle(0.0f,500)') < nav.index('PID_set_center_cross_heading(center_through)')
assert 'while(!wukuaipingtai_motion_done()) delay_ms1(2);' not in nav
assert nav.index('if(tray_clearance_pending) finish_empty_tray_clearance();') < nav.index('set_wukuaipingtai_Angle(0.0f,500)')

# 回库连接点禁止等待机构，最终斜线结束后才补做剩余准备。
assert 'if(target!=ST_START) nav_arm_station_prepare(target);' in nav
home=c_function(s,'navigate_temp_to_start')
assert home.index('PID_car_move_distance(')<home.index('nav_arm_station_prepare(ST_START)')
