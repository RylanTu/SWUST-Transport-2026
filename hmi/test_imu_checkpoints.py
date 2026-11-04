"""编译当前发车零位和到站验收函数，验证屏幕错误与0.3度验收。"""
from pathlib import Path
import sys,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'firmware/tests'))
from source_for_tests import read_inline,c_function
source=(ROOT/'firmware/app/main.c').read_text(encoding='utf8')
code=read_inline(ROOT/'firmware/app/main.c','start_heading_prepare.h')
code+=c_function(source,'station_heading_error')+c_function(source,'station_heading_ready_limit')
prefix=r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <math.h>
#define WIT_HAL_OK 0
#define USART2 2
#define USART_IT_RXNE 1
#define ENABLE 1
static unsigned now,mode,zeroed,station_heading_corrections,corrections;
static int match_stats;
static float nav_heading_target,fAngle[3],fAcc[3],fGyro[3],measured;
static const char *status;
static uint32_t pwm_sample_millis(void){return now;}
static void car_move(int a,int b,int c){assert(a==0&&b==0&&c==0);}
static void hmi_show_stats(const void*s,const char*t){(void)s;status=t;}
static void hmi_show_vision_state(const char*t){status=t;}
static void delay_ms1(unsigned ms){now+=ms;}
static void imu_yaw_sample(float*y,uint32_t*s,uint32_t*t){
 *s=mode==1?0:now+1;*t=mode==1?0:now;*y=mode==2?(float)now/20:zeroed?(mode==4?1:0):37;
}
static int WHT101_ANGLEZCali(void){zeroed=1;return mode==3?-1:0;}
static void imu_scan(float*a,float*g,float*f){(void)a;(void)g;f[2]=measured;}
static void USART_ITConfig(int a,int b,int c){(void)a;(void)b;(void)c;}
static void PID_move(int a,int b,int c,int ms,float y,int kind){
 assert(a==0&&b==0&&c==0&&ms==650&&kind==7);++corrections;if(mode==5)measured=y+.2f;
}
'''
suite=r'''
int main(void){
 for(mode=0;mode<5;++mode){now=zeroed=0;int ok=start_heading_prepare();
  if(mode==0){assert(ok&&zeroed&&now>=700&&!strcmp(status,"IMU ZERO CHECK"));}
  else{assert(!ok);const char* expected=mode==1?"IMU DATA STALE":mode==2?"IMU NOT STILL":mode==3?"IMU ZERO CMD ERR":"IMU ZERO CHECK ERR";assert(!strcmp(start_heading_failure,expected));}
 }
 nav_heading_target=-179;assert(fabsf(station_heading_error(179)-2)<.001f);
 nav_heading_target=90;measured=90.29f;corrections=0;mode=0;
 assert(station_heading_ready_limit(.3f)&&corrections==0);
 measured=90.31f;assert(!station_heading_ready_limit(.3f)&&corrections==2&&!strcmp(status,"YAW NOT READY"));
 measured=90.5f;mode=5;corrections=0;assert(station_heading_ready_limit(.3f)&&corrections==1);
 measured=NAN;assert(!station_heading_ready_limit(.3f)&&!strcmp(status,"IMU INVALID"));
 measured=120;assert(!station_heading_ready_limit(.3f)&&!strcmp(status,"YAW TOO FAR"));
 puts("PASS: current IMU zero stages, stale/moving/failed calibration, wrap, 0.3-degree gate and bounded corrections");
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.c').write_text(prefix+code+suite,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True,timeout=10)
