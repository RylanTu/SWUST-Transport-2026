from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf-8')
s=s[s.index('void PID_DIL('):s.index('static uint32_t translation_imu_sequence')]
harness=r"""
#include <stdint.h>
#include <assert.h>
#include "navigation_config.h"
#define TIM4 0
static int heading_pid,turn_pid,*motion_pid;
static uint32_t motion_tick_ms,delay_time,real_time,arr;
static int vx,vy,omiga;static float targetValue;
static void TIM_SetAutoreload(int t,uint32_t value) {arr=value;}
"""
suite=r"""
int main(void) {
 motion_pid=&heading_pid;
 PID_DIL(100,0,0,1000,10);
 assert(motion_tick_ms==NAV_HEADING_CONTROL_PERIOD_MS);
 assert(arr==NAV_HEADING_CONTROL_PERIOD_MS*100-1 && delay_time==1000 && real_time==0);
 PID_DIL(0,100,0,1000,10);assert(motion_tick_ms==NAV_HEADING_CONTROL_PERIOD_MS);
 PID_DIL(0,0,0,1000,90);assert(motion_tick_ms==50 && arr==4999);
 motion_pid=&turn_pid;
 PID_DIL(0,0,0,1000,180);assert(motion_tick_ms==50 && arr==4999);
 PID_DIL(100,0,0,1000,10);assert(motion_tick_ms==50);
 return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'period.c';exe=Path(d)/'period.exe';c.write_text(harness+s+suite)
 for period in (25,50):
  subprocess.run(['gcc',f'-DNAV_HEADING_CONTROL_PERIOD_MS={period}','-I',str(ROOT/'firmware/app'),str(c),'-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
  subprocess.run(['gcc',f'-DNAV_HEADING_CONTROL_PERIOD_MS={period}',str(ROOT/'firmware/tests/chassis_position_stream_test.c'),'-lm','-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
print('Heading period: 25/50 ms selection, independent turn cadence, equal endpoint travel and wheel speed passed')
