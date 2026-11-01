from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
root=Path(__file__).resolve().parents[2]
fn=c_function((root/'firmware/app/main.c').read_text(encoding='utf8'),'nav_station_visual_align')
prefix=r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "station_visual_servo.h"
#include "robot_config.h"
static float pos[3],goal[3],fAngle[3],fAcc[3],fGyro[3];
static int missing,moves;static float largest_move;
static const float truth[3][3]={{-1.9f,.4f,1.2f},{.3f,2.0f,-.8f},{.001f,-.002f,-1.0f}};
static int nav_station_visual_sample(float f[3]) {
 if(missing)return 0;
 for(int i=0;i<3;i++){f[i]=0;for(int j=0;j<3;j++)f[i]+=truth[i][j]*(pos[j]-goal[j]);}
 return 1;
}
static int nav_station_visual_move(float f,float l,float a){
 assert(a==0);pos[0]+=f;pos[1]+=l;pos[2]+=a;fAngle[2]=pos[2];moves++;
 if(hypotf(f,l)>largest_move)largest_move=hypotf(f,l);return 1;
}
static void imu_scan(float*a,float*b,float*c){(void)a;(void)b;(void)c;}
static void hmi_show_vision_state(const char*s){(void)s;}
static void hmi_set_text(const char*a,const char*b){(void)a;(void)b;}
'''
suite=r'''
int main(void){
 float e[3],out[3],zero[3][3]={{0}};
 assert(station_visual_decode((const unsigned char*)"+0123-0045+0067",e));
 assert(fabsf(e[0]-12.3f)<.001f && fabsf(e[1]+4.5f)<.001f && fabsf(e[2]-.67f)<.001f);
 assert(!station_visual_decode((const unsigned char*)"01234-0045+0067",e));
 assert(!station_visual_solve(zero,e,out));
 /* Unknown axis signs and coupled yaw: first call learns rather than assumes. */
 goal[0]=65;goal[1]=-35;goal[2]=2;
 assert(nav_station_visual_align());
 nav_station_visual_sample(e);assert(fabsf(e[0])<=1 && fabsf(e[1])<=1);
 assert(largest_move>20 && largest_move<=40.001f);
 /* Reuse the learned map for a new station and re-check actual pixels. */
 goal[0]=10;goal[1]=20;goal[2]=0;
 assert(nav_station_visual_align());
 missing=1;moves=0;assert(!nav_station_visual_align());assert(moves==0);
 puts("PASS: signed packet, singular map rejection, translation-only, no visual yaw, 40mm steps, closed-loop convergence, camera-loss stop");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as d:
 p=Path(d);(p/'test.c').write_text(prefix+fn+suite,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-I'+str(root/'firmware/drivers/board'),'-I'+str(root/'firmware/app'),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
