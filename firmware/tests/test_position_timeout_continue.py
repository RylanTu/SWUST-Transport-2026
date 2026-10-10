from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
a=s.index('    if(!chassis_stream_finish() && motion_error==MOTION_OK)');b=s.index('    if(v_x!=0 || v_y!=0) car_move',a)
harness=r'''
#include <assert.h>
#include <string.h>
#define MOTION_OK 0
#define MOTION_POSITION_TIMEOUT 1
#define MOTION_IMU_STALE 2
static unsigned motion_error,stream_finish_feedback_mask;
static int stream_finish_heading_ready,finish_ok,diagnostics,warnings;
static int chassis_stream_finish(void) {return finish_ok;}
static void PID_motion_diagnostics(void) {assert(motion_error==MOTION_POSITION_TIMEOUT);diagnostics++;}
static void Serial_SendString(const char *text) {assert(strstr(text,"TIMEOUT CONTINUE"));warnings++;}
static void finish(void) {
'''
suite=r'''
}
int main(void) {
 stream_finish_feedback_mask=15;stream_finish_heading_ready=1;finish();
#if NAV_POSITION_TIMEOUT_CONTINUE_ENABLED
 assert(motion_error==MOTION_OK && diagnostics==1 && warnings==1);
#else
 assert(motion_error==MOTION_POSITION_TIMEOUT && !diagnostics && !warnings);
#endif
 motion_error=MOTION_OK;stream_finish_feedback_mask=7;finish();
 assert(motion_error==MOTION_POSITION_TIMEOUT);
 motion_error=MOTION_OK;stream_finish_feedback_mask=15;stream_finish_heading_ready=0;finish();
 assert(motion_error==MOTION_POSITION_TIMEOUT);
 motion_error=MOTION_IMU_STALE;stream_finish_heading_ready=1;finish();
 assert(motion_error==MOTION_IMU_STALE);
 motion_error=MOTION_OK;finish_ok=1;finish();assert(motion_error==MOTION_OK);
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'test.c';exe=Path(d)/'test.exe';p.write_text(harness+s[a:b]+suite)
 for flag in (0,1):
  subprocess.run(['gcc','-std=c99','-DNAV_POSITION_TIMEOUT_CONTINUE_ENABLED='+str(flag),str(p),'-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
print('Position timeout: residual warning continues; fresh feedback/heading required; IMU faults preserved; switch tested')
