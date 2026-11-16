"""编译实际让位/回库函数，验证往返、方向和辅助标定表；不操作硬件。"""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
from build_profile import profile_flags
root=Path(__file__).resolve().parents[2]
main=(root/'firmware/app/main.c').read_text(encoding='utf8')
prefix=r'''
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <assert.h>
#include "robot_config.h"
#include "nav_body_geometry.h"
#include "motion_calibration_plan.h"
typedef struct{int16_t x,y;}NavPoint;
typedef struct{unsigned start_zone;}RouteConfig;
static const NavPoint nav_points[9]=NAV_POINT_INITIALIZER,nav_start_points[2]=NAV_START_INITIALIZER;
static const NavPoint nav_turn_clearance[9]=NAV_TURN_CLEARANCE_INITIALIZER;
static unsigned nav_current_node,nav_road_reversed,match_stats,moves,turns,zero_only;
static float nav_heading_target,x,y;
#define ST_START 0
static unsigned park_preparations;
static void nav_arm_station_prepare(unsigned target){assert(target==ST_START);park_preparations++;}
static void nav_require_motion(void){}
static void safe_stop(void *s,const char *t){(void)s;(void)t;assert(0);}
static void PID_set_finish_zero_only(unsigned v){zero_only=v;}
static void nav_step_checkpoint(const char*s,unsigned n){(void)s;(void)n;}
static void nav_undo_node_trim(void){}
static void PID_car_move_distance(float f,float l,float h,int speed){
 (void)speed;float a=h*.01745329252f;
 float cf=f*cosf(a)+l*sinf(a),cl=-f*sinf(a)+l*cosf(a);
 x-=cl/NAV_WORLD_X_SIGN;y-=cf/NAV_WORLD_Y_SIGN;moves++;
}
static int nav_turn_checked(float h){
 /* 真正转动时应已经站在让位点，而不是临边作业点。 */
 assert(fabsf(x-(nav_points[nav_current_node].x+nav_turn_clearance[nav_current_node].x))<.01f);
 assert(fabsf(y-(nav_points[nav_current_node].y+nav_turn_clearance[nav_current_node].y))<.01f);
 nav_heading_target=h;turns++;return 1;
}
static void nav_go(const RouteConfig*c,int target,unsigned n){
 (void)target;nav_current_node=n;x=nav_points[n].x;y=nav_points[n].y;
 nav_heading_target=c->start_zone==1?90:-90;
}
'''
code=prefix+'\n'.join(c_function(main,n) for n in ('nav_road_axes','nav_world_translate','nav_turn','navigate_temp_to_start'))+r'''
int main(void){
 static const NavPoint trims[9]=NAV_TRIM_INITIALIZER;
 static const float dock[5]=NAV_DOCK_INITIALIZER;
 for(unsigned n=0;n<9;n++){
  assert(!trims[n].x&&!trims[n].y);
  assert(!nav_turn_clearance[n].x&&!nav_turn_clearance[n].y);
 }
 for(unsigned n=0;n<5;n++)assert(dock[n]==0);
 assert(nav_points[3].x==290 && nav_points[3].y==1200);
 for(unsigned n=1;n<8;n+=2){
  nav_current_node=n;x=nav_points[n].x;y=nav_points[n].y;nav_heading_target=90;moves=0;
  nav_turn(-90);
  assert(moves==0); /* 实际nav_turn不得发任何让位/退回平移指令。 */
  assert(fabsf(x-nav_points[n].x)<.01f&&fabsf(y-nav_points[n].y)<.01f);
 }
 for(unsigned z=1;z<=2;z++){
  RouteConfig c={z};moves=0;nav_road_reversed=1;park_preparations=0;
  navigate_temp_to_start(&c);
  assert(fabsf(x-2250)<.01f&&fabsf(y-(z==1?150:2250))<.01f);
  assert(moves==1);assert(!zero_only&&!nav_road_reversed);
  assert(park_preparations==1);
 }
#if MOTION_CALIBRATION_MODE
 assert(motion_calibration_count()==13);
 static const float f[5]={-205,175,-125,125,0};
 /* 当前原料道路y=240、起点1中心y=150，回库侧向差为90mm。 */
 static const float l[5]={-125,-125,90,0,200};
 for(unsigned i=0;i<13;i++){
  MotionCalibrationStep s;assert(motion_calibration_step(i,&s));assert(!s.curve);
  if(i>=8){assert(fabsf(s.forward_mm-f[i-8])<.01f);assert(fabsf(s.lateral_mm-l[i-8])<.01f);}
 }
#else
 assert(BASIC_MOTION_ONLY); /* 同时覆盖无视觉与当前视觉修正模式。 */
 assert(nav_points[7].y==2050);
 assert(nav_points[7].y-nav_points[1].y-NAV_RAW_TO_ROUGH_SHORTEN_MM==1760);
 assert(nav_points[6].y==2050 && nav_points[8].y==2050);
 assert(nav_points[6].y-nav_points[3].y==850); /* 恢复暂存节点原位置及相邻路段长度。 */
#endif
 puts("PASS no turn retreat or dock trim, TEMP at 290/1200, both returns, 13 diagnostic items");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as d:
 p=Path(d);c=p/'test.c';exe=p/'test.exe';c.write_text(code,encoding='utf8')
 for action, vision in ((18,0),(0,0),(0,1)):
  flags=profile_flags(p,MOTION_CALIBRATION_ACTION=action,BASIC_MOTION_ONLY=1,NAV_MOTION_STATION_VISION=vision)
  subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Ifirmware/app','-Ifirmware/drivers/board',*flags,str(c),'firmware/app/robot_parameters.c','-lm','-o',str(exe)],cwd=root,check=True)
  subprocess.run([str(exe)],check=True)
