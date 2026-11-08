"""离线执行实际纯运动对位函数：握手、方向、整段修正及失败路径。"""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
root=Path(__file__).resolve().parents[2]
fn=c_function((root/'firmware/app/main.c').read_text(encoding='utf8'),'nav_station_visual_align')
code=r'''#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#include <stdarg.h>
#define ARM_TRAY_YAW_DEG 155.2f
#define SERIAL_MSG_STATUS 1
#define SERIAL_MSG_ERROR 2
#define SERIAL_MSG_POSITION 3
#define VISION_TIMEOUT_MS 8000
#define NAV_MOTION_STATION_TOLERANCE_MM 2.0f
#define NAV_MOTION_STATION_TOTAL_MM 240.0f
#define NAV_FINE_ALIGN_SPEED 50
#define MOTION_OK 0
#define ST_TEMP 4
#define NAV_LEG_COUNT 8
static int current_station=3,refinement;
static struct {unsigned cursor;} nav_mission={3};
static unsigned char Serial_RxPacket[20];
static int station_prefetched_command,mode,reads,moves,waits;
static float nav_heading_target=90,nav_camera_x,nav_camera_y,fx,fy;
static uint32_t pwm_millis(void){return 123;}
static int yuantai_motion_done(void){return 1;}
static float arm_yaw_estimated_deg(void){return mode==5?100:155.2f;}
static void Serial_ClearRxPacket(void){memset(Serial_RxPacket,0,20);}
static void Serial_Printf(const char*f,...){if(strncmp(f,"#H,",3)==0){va_list ap;unsigned long t;double a;va_start(ap,f);t=va_arg(ap,unsigned long);a=va_arg(ap,double);refinement=va_arg(ap,int);va_end(ap);assert(strstr(f,",M"));assert(t==123&&fabs(a-155.2)<.01);}}
static int Serial_GetRxMessage(int kind){if(mode==2)return 0;if(kind==1){memcpy(Serial_RxPacket,"H0000007B",9);return 1;}return 0;}
static void delay_ms1(int x){if(x==120)waits++;}
static void hmi_show_vision_state(const char*s){(void)s;}
static int wait_serial_message(char c,int k,int ms){assert(c=='7'&&k==3);(void)ms;reads++;Serial_RxPacket[8]=mode==3?'4':'2';Serial_RxPacket[9]='A';return mode!=4;}
static void station_decode_offset(int fine,float*x,float*y){assert(!fine);*x=fx;*y=fy;}
static void PID_car_move_distance(float x,float y,float heading,int speed){assert(heading==90&&speed==50);assert(fabsf(x-fx)<.001f&&fabsf(y-fy)<.001f);moves++;if(mode!=6){fx-=x;fy-=y;}}
static int PID_motion_error(void){return mode==7?1:0;}
'''+fn+r'''
int main(void){
 for(unsigned cursor=0;cursor<=8;cursor++)for(int station=0;station<=4;station++){
  current_station=station;nav_mission.cursor=cursor;fx=fy=0;
  assert(nav_station_visual_align());
  assert(refinement==((station==ST_TEMP&&cursor==7)?'P':'E'));
 }
 current_station=3;nav_mission.cursor=3;waits=moves=reads=0;
 mode=0;fx=60;fy=-30;assert(nav_station_visual_align());assert(moves==1&&fabsf(fx)<=2&&fabsf(fy)<=2);assert(waits==2);
 moves=reads=0;fx=100;fy=-80;assert(nav_station_visual_align());assert(moves==1);
 moves=reads=waits=0;fx=fy=0;assert(nav_station_visual_align());assert(moves==0&&reads==2);assert(waits==1);
 for(mode=2;mode<=5;mode++){moves=reads=0;assert(!nav_station_visual_align());assert(!moves);}
 mode=6;fx=100;fy=0;assert(!nav_station_visual_align());
 mode=7;fx=20;assert(!nav_station_visual_align());
 puts("PASS: calibrated shared XY steps, IMU target, handshake, timeout, invalid ring, travel cap, motor failure");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
 p=Path(folder);(p/'test.c').write_text(code,encoding='utf8')
 subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c99',str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
