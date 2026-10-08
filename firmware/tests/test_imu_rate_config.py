from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/imu/imu.c').read_bytes().decode('latin1')
s=s[s.index('/* IMU_RATE_CONFIG_BEGIN */'):s.index('/* IMU_RATE_CONFIG_END */')]
harness=r"""
#include <stdint.h>
#include <assert.h>
#include "REG.h"
#define WIT_BAUD_115200 6
#define WIT_HAL_OK 0
static float realbaud;
static char s_cDataUpdate;
static int baud_ok,link_ok,content_ok,baud_calls,rate_calls,recover_calls;
static int WitSetUartBaud(int b) {assert(b==6);++baud_calls;return baud_ok?0:-1;}
static void Usart2Init(unsigned b) {assert(b==115200);}
static int WitReadReg(int r,int n) {assert(r==AX && n==3);return 0;}
static void delay_ms(int ms) {if(ms==100 && link_ok)s_cDataUpdate=1;}
static int AutoScanSensor(void) {++recover_calls;return 1;}
static int WitSetContent(int c) {assert(c==(RSW_ACC|RSW_GYRO|RSW_ANGLE|RSW_MAG));return content_ok?0:-1;}
static int WitSetOutputRate(int r) {
#if NAV_IMU_OUTPUT_RATE_HZ == 100
 assert(r==RRATE_100HZ);
#else
 assert(r==RRATE_50HZ);
#endif
 ++rate_calls;return 0;
}
"""
suite=r"""
int main(void) {
 baud_ok=link_ok=content_ok=1;realbaud=115200;
 ConfigureNavigationImu();assert(rate_calls==1 && baud_calls==0);
 realbaud=9600;ConfigureNavigationImu();assert(rate_calls==2 && baud_calls==1);
 realbaud=9600;baud_ok=0;ConfigureNavigationImu();assert(rate_calls==2);
 baud_ok=1;link_ok=0;ConfigureNavigationImu();assert(rate_calls==2 && recover_calls==1);
 realbaud=115200;content_ok=0;ConfigureNavigationImu();assert(rate_calls==2);
 return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
 for rate in (50,100):
  c=Path(d)/'rate.c';exe=Path(d)/'rate.exe';c.write_text(harness+s+suite)
  subprocess.run(['gcc',f'-DNAV_IMU_OUTPUT_RATE_HZ={rate}','-I',str(ROOT/'firmware/drivers/imu'),str(c),'-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
print('IMU rate: 50/100 Hz, baud transition, link recovery and command failure paths passed')
