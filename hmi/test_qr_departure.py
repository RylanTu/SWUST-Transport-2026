"""Execute the actual navigation departure branch with host C stubs."""
from pathlib import Path
import subprocess,tempfile,unittest,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"firmware/tests"))
from source_for_tests import c_function
ROOT=Path(__file__).resolve().parents[1]
class QRDepartureTests(unittest.TestCase):
 def test_qr_starts_translation_without_duplicate_turn_holds(self):
  s=(ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
  # 直接执行当前道路函数的离站准备段；实际路径积分由固件路线测试覆盖。
  prepare=c_function(s,'nav_go_path').split('    nav_departed_early = 0;',1)[0]+'    nav_departed_early = 0;\n}\n'
  stubs=r"""
#include <stdint.h>
#include <stdio.h>
#include <assert.h>
#include <math.h>
#define NAV_FIELD_CALIBRATED 1
#define NAV_WORLD_X_SIGN 1
#define NAV_WORLD_Y_SIGN 1
#define NAV_ROUTE_SPEED 40
#define NAV_POINT_CALIBRATION_MODE 0
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
typedef struct {int locked,start_zone,obstacle_mask;} RouteConfig;
typedef struct {int count;uint8_t nodes[2];} NavLeg;
static NavLeg path={2,{0,1}};

static struct {int cursor;} nav_mission;
static int match_stats,current_station,turns,leaves,moves,turns_at_first_move;
static uint8_t nav_current_node;
static float nav_camera_x,nav_camera_y,nav_heading_target;
static float nav_dock_mm[5]={0},nav_station_yaw[5]={0,0,90,-90,-180};
#define NAV_HEADING_PLANNER_ENABLED 0
#define NAV_LEG_COUNT 8
#define NAV_CENTER_CROSS_SPEED 30
#define NAV_CURVE_RADIUS_MM 150
#define NAV_ROUGH_TO_TEMP_CURVE_RADIUS_MM 150
#define NAV_OUTER_PATH_HEADING_ENABLED 0
static int nav_park_extended,raw_visit_count,tray_clearance_pending,nav_arrival_target,nav_arm_prepared,nav_road_reversed,nav_departed_early;
typedef struct {int facing,reverse,turns_before,turns_after;float before_ms,after_ms;} NavHeadingChoice;
static NavHeadingChoice nav_heading_choice[8];
static void PID_test_log(const char*s,...){(void)s;}
static int nav_raw_longitudinal_leg(const NavLeg*l,int a,int b){(void)l;(void)a;(void)b;return 0;}
static float nav_raw_longitudinal_extra(int a,int b){(void)a;(void)b;return 0;}
static float nav_raw_lateral_extra(int z,int a,int b,int n){(void)z;(void)a;(void)b;(void)n;return 0;}
static int nav_raw_lateral_leg(const NavLeg*l,float x){(void)l;(void)x;return 0;}
static void finish_empty_tray_clearance(void){}
static void PID_set_overlap_work(void(*f)(void)){(void)f;}
static int nav_outer_leg_reversed(const RouteConfig*c,int a,int b){(void)c;(void)a;(void)b;return 0;}
static int nav_outer_right_arm_active(int z,int mask){(void)z;(void)mask;return 0;}
static float nav_leg_heading(const NavLeg*l,int end){(void)l;(void)end;return 0;}
static void Serial_SendString(const char*s){(void)s;}

static void hmi_show_stats(void *a,const char *b){(void)a;(void)b;}
static void safe_stop(void *a,const char *b){(void)a;(void)b;assert(0);}
static const NavLeg *nav_cached_leg(int a,int b,int c,int d){(void)a;(void)b;(void)c;(void)d;return &path;}
static void nav_turn(float y){turns++;nav_heading_target=y;}
static void nav_leave_station(void){leaves++;nav_turn(0);}
static void nav_undo_node_trim(void){}


static void hmi_set_text(const char *a,const char *b){(void)a;(void)b;}
static void hmi_command(const char *a){(void)a;}
static void PID_car_move_distance(float a,float b,float c,int d){(void)c;(void)d;if(a==0&&b==0)return;if(!moves)turns_at_first_move=turns;moves++;}
static void reset(void){turns=leaves=moves=turns_at_first_move=0;nav_camera_x=nav_camera_y=nav_heading_target=0;current_station=ST_QR;}
"""
  suite=r"""
int main(void){RouteConfig c={1,1,0};
 reset();nav_go_path(&c,ST_RAW,1,0,1,0);assert(leaves==0&&turns==0);
 reset();nav_camera_x=3;nav_go_path(&c,ST_RAW,1,0,1,0);assert(leaves==1&&turns==2);
 reset();current_station=ST_ROUGH;nav_go_path(&c,ST_RAW,1,0,1,0);assert(leaves==1&&turns==2);
 reset();nav_heading_target=90;nav_go_path(&c,ST_RAW,1,0,1,0);assert(leaves==1&&turns==2);
 return 0;}
"""
  with tempfile.TemporaryDirectory() as folder:
   p=Path(folder)/'qr.c';exe=Path(folder)/'qr.exe';p.write_text(stubs+prepare+suite)
   subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-unused-variable','-Wno-unused-but-set-variable','-Wno-unused-parameter',str(p),'-o',str(exe)],check=True)
   subprocess.run([str(exe)],check=True)
if __name__=='__main__':unittest.main()
