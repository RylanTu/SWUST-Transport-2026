from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
a=s.index('static uint8_t align_station_once(');b=s.index('/* ALIGN_STATION_RETRY_BEGIN */',a)
harness=r'''
#include <stdint.h>
#include <math.h>
#include <assert.h>
#define SERIAL_MSG_POSITION 0
#define VISION_TIMEOUT_MS 8000
#define STATION_INITIAL_MOTION_GAIN 1
#define STATION_COARSE_TOLERANCE_MM 2
#define STATION_COARSE_STEP_MM 80
#define STATION_FINE_TOLERANCE_MM 2
#define STATION_FINE_STEP_MM 30
#define STATION_FINE_RETRY_MAX 3
#define STATION_FINE_RETRY_STEP_MM 20
#define STATION_FINE_RETRY_TOTAL_MM 60
#define STATION_LINE_TOLERANCE_DEG 1
#define NAV_COARSE_ALIGN_SPEED 100
#define NAV_FINE_ALIGN_SPEED 100
static uint8_t Serial_RxPacket[16];
static float direct_x,direct_y,x_origin,y_origin;
static int mode,fine_reads,line_reads,moves,observations,event_count;
static float nav_heading_target,nav_camera_x,nav_camera_y;
static uint8_t station_heading_corrections;
static char events[64];
static void event(char value) {events[event_count++]=value;}
static uint8_t station_align_line(uint8_t c,uint8_t *ready,uint8_t parallel) {
 (void)c;*ready=1;Serial_RxPacket[8]='2';event(parallel?'L':'C');
 if(!parallel) {observations++;return 1;}
 line_reads++;
 if(mode==6 && line_reads>=2) return 0;
 if((mode==3 && line_reads==2) || (mode==5 && line_reads>=2)) nav_heading_target+=1;
 if(mode==4 && line_reads==2) nav_camera_x+=30;
 return 1;
}
static uint8_t wait_serial_message(uint8_t c,int type,int timeout) {
 (void)type;(void)timeout;
 Serial_RxPacket[8]='2';Serial_RxPacket[9]='A';
 if(c=='8') {event('F');fine_reads++;x_origin=mode==2 && fine_reads==1?10:0;y_origin=0;}
 else line_reads++;
 return 1;
}
static uint8_t station_line_angle(float *angle) {
 if(mode==7)return 0;
 *angle=((mode==1 || mode==4 || mode==6) && fine_reads==1) || mode==5 ? 2.0f:.5f;
 return 1;
}
static uint8_t station_heading_ready(void) {
 if(mode==3 && fine_reads==1) station_heading_corrections++;
 return 1;
}
static void hmi_show_vision_state(const char *s) {(void)s;}
static void hmi_show_vision_point(const char *s) {(void)s;}
static void transfer_position_sehuan(int a,int b) {(void)a;(void)b;direct_x=mode==2?10:0;direct_y=0;}
static float station_fine_x_mm(float x) {return x;}
static float station_fine_y_mm(float y) {return y;}
static float station_one_pass_gain(float a,float b,float c) {(void)a;(void)b;(void)c;return 1;}
static float station_one_pass_command(float e,float g,float tol,float max) {(void)max;return fabsf(e)<=tol?0:e*g;}
static uint8_t nav_camera_adjust(float x,float y,int speed) {(void)speed;event('M');if(x || y)moves++;nav_camera_x+=x;nav_camera_y+=y;return 1;}
static float station_step(float e,float max) {return fmaxf(-max,fminf(max,e));}

'''
suite=r'''
static void reset(int value) {
 mode=value;fine_reads=line_reads=moves=observations=event_count=0;
 nav_heading_target=nav_camera_x=nav_camera_y=0;station_heading_corrections=0;
}
int main(void) {
 reset(0);assert(align_station_once('7','8'));
 assert(events[0]=='C' && events[1]=='M' && events[2]=='L' && events[3]=='F');
 assert(fine_reads==1 && line_reads==1 && moves==0 && observations==1);
 reset(1);assert(align_station_once('7','8'));assert(fine_reads==2 && line_reads==2);
 reset(2);assert(align_station_once('7','8'));assert(fine_reads==2 && moves==2);
 reset(3);assert(align_station_once('7','8'));assert(fine_reads==2 && line_reads==1);
 reset(4);assert(align_station_once('7','8'));assert(fine_reads==2 && line_reads==2);
 reset(5);assert(!align_station_once('7','8'));assert(fine_reads==4);
 reset(6);assert(!align_station_once('7','8')); /* Parallel retry failure. */
 reset(7);assert(!align_station_once('7','8')); /* Legacy fine packet lacks angle. */
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'test.c';exe=Path(d)/'test.exe';p.write_text(harness+s[a:b]+suite)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(p),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('Station: coarse before yaw; fine checks XY and yaw together; every rotation/search reacquires XY; retries bounded')
