"""Execute the actual navigation departure branch with host C stubs."""
from pathlib import Path
import subprocess,tempfile,unittest
ROOT=Path(__file__).resolve().parents[1]
class QRDepartureTests(unittest.TestCase):
 def test_qr_starts_translation_without_duplicate_turn_holds(self):
  s=(ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
  start=s.index('static void nav_go(const RouteConfig *config, Station target, uint8_t target_node)\n{')
  end=s.index('static void navigate_start_to_qr',start)
  stubs=r"""
#include <stdint.h>
#include <stdio.h>
#include <assert.h>
#define NAV_FIELD_CALIBRATED 1
#define NAV_WORLD_X_SIGN 1
#define NAV_WORLD_Y_SIGN 1
#define NAV_ROUTE_SPEED 40
#define NAV_POINT_CALIBRATION_MODE 0
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
typedef struct {int locked,start_zone,obstacle_mask;} RouteConfig;
typedef struct {int count;uint8_t nodes[2];} NavLeg;
static NavLeg path={2,{0,1}};
static struct {float x,y;} nav_points[2]={{0,0},{100,0}};
static struct {int cursor;} nav_mission;
static int match_stats,current_station,turns,leaves,moves,turns_at_first_move;
static uint8_t nav_current_node;
static float nav_camera_x,nav_camera_y,nav_heading_target;
static float nav_dock_mm[5]={0},nav_station_yaw[5]={0,0,90,-90,-180};
static char tjcstr[80];
static void hmi_show_stats(void *a,const char *b){(void)a;(void)b;}
static void safe_stop(void *a,const char *b){(void)a;(void)b;assert(0);}
static const NavLeg *nav_cached_leg(int a,int b,int c,int d){(void)a;(void)b;(void)c;(void)d;return &path;}
static void nav_turn(float y){turns++;nav_heading_target=y;}
static void nav_leave_station(void){leaves++;nav_turn(0);}
static void nav_undo_node_trim(void){}
static void nav_apply_node_trim(uint8_t n){(void)n;}
static int nav_edge_index(int a,int b){(void)a;(void)b;return 0;}
static void hmi_set_text(const char *a,const char *b){(void)a;(void)b;}
static void hmi_command(const char *a){(void)a;}
static void PID_car_move_distance(float a,float b,float c,int d){(void)c;(void)d;if(a==0&&b==0)return;if(!moves)turns_at_first_move=turns;moves++;}
static void reset(void){turns=leaves=moves=turns_at_first_move=0;nav_camera_x=nav_camera_y=nav_heading_target=0;current_station=ST_QR;}
"""
  suite=r"""
int main(void){RouteConfig c={1,1,0};
 reset();nav_go(&c,ST_RAW,1);assert(moves==1&&turns_at_first_move==0&&leaves==0&&turns==1);
 reset();nav_camera_x=3;nav_go(&c,ST_RAW,1);assert(leaves==1&&turns_at_first_move==2);
 reset();current_station=ST_ROUGH;nav_go(&c,ST_RAW,1);assert(leaves==1&&turns_at_first_move==2);
 reset();nav_heading_target=90;nav_go(&c,ST_RAW,1);assert(leaves==1&&turns_at_first_move==2);
 return 0;}
"""
  with tempfile.TemporaryDirectory() as folder:
   p=Path(folder)/'qr.c';exe=Path(folder)/'qr.exe';p.write_text(stubs+s[start:end]+suite)
   subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(p),'-o',str(exe)],check=True)
   subprocess.run([str(exe)],check=True)
if __name__=='__main__':unittest.main()
