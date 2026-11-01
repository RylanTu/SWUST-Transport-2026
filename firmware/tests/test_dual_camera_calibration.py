from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
root=Path(__file__).resolve().parents[2]
s=(root/'firmware/app/main.c').read_text(encoding='utf8');fn=c_function(s,'dual_calibration_chassis')
code=r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#define NAV_START_SPEED 100
#define MOTION_OK 0
static float fAcc[3],fGyro[3],fAngle[3],nav_heading_target,px,py,turned;
static uint32_t stamp=1000,sequence=1;static int count,error;
static void imu_scan(float*a,float*b,float*c){(void)a;(void)b;(void)c;}
static void imu_yaw_sample(float*y,uint32_t*q,uint32_t*t){*y=fAngle[2];*q=sequence;*t=stamp;}
static uint32_t pwm_sample_millis(void){return 1000;}
static void nav_set_heading_reference(float a){nav_heading_target=a;}
static void PID_car_move_distance(float x,float y,float a,int v){px=x;py=y;count++;assert(a==fAngle[2]);(void)v;}
static int nav_turn_checked(float a){turned=a;count++;return 1;}
static void car_move(int x,int y,int z){assert(!x&&!y&&!z);}
static int PID_motion_error(void){return error;}
'''+fn+r'''
int main(void){
 assert(!strcmp(dual_calibration_chassis('X',10),"DONE"));assert(count==1&&px==10&&py==0);
 assert(!strcmp(dual_calibration_chassis('Y',-20),"DONE"));assert(px==0&&py==-20);
 count=0;dual_calibration_chassis('X',21);dual_calibration_chassis('W',51);dual_calibration_chassis('X',0);assert(count==0);
 fAngle[2]=179;dual_calibration_chassis('W',30);assert(turned==-178);
 count=0;stamp=0;assert(!strcmp(dual_calibration_chassis('X',10),"IMU INVALID"));assert(!count);
 stamp=1000;error=1;assert(!strcmp(dual_calibration_chassis('X',10),"MOTION FAILED"));
 puts("PASS: calibration range, signs, wrap, fresh IMU, and position failure");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as d:
 p=Path(d);(p/'t.c').write_text(code,encoding='utf8')
 subprocess.run(['gcc','-std=c99',str(p/'t.c'),'-lm','-o',str(p/'t.exe')],check=True)
 subprocess.run([str(p/'t.exe')],check=True)
