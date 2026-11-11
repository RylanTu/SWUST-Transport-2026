"""离线执行实际动态扫码分支，不访问硬件；验证到原料区结束及有限等待。"""
from pathlib import Path
import subprocess
import tempfile
from build_profile import profile_flags

ROOT=Path(__file__).resolve().parents[2]
source=(ROOT/'firmware/app/main.c').read_text(encoding='utf8')
a=source.index('#if NAV_DYNAMIC_QR_TEST\n',source.index('    start_projection_prepare();'))
b=source.index('\n#else',a)
body=source[a+len('#if NAV_DYNAMIC_QR_TEST\n'):b]
prefix=r'''
#include <assert.h>
#include <string.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include "robot_config.h"
#define SERIAL_MSG_TASK 1
#define SERIAL_MSG_ERROR 2
static int route_config,match_stats,task_plan,vision_online=1;
static unsigned task_plan_ready,qr_request_inflight,scenario,elapsed,sends,raw,joined,displayed;
static const char *ending;
static jmp_buf done;
static void safe_stop(void*p,const char*text){(void)p;ending=text;longjmp(done,1);}
static void hmi_show_vision_state(const char*s){(void)s;}
static void hmi_show_task(void*p){(void)p;displayed++;}
static void Serial_ClearRxPacket(void){}
static void Serial_SendByte(char c){assert(c=='1');sends++;}
static int navigate_start_to_qr(void*p){(void)p;if(joined){raw++;sends++;}return joined;}
static void navigate_qr_to_raw(void*p){(void)p;raw++;}
static int Serial_GetRxMessage(unsigned type){
 if(type==SERIAL_MSG_ERROR)return scenario==4;
 return scenario==0 || scenario==3 || (scenario==1 && elapsed>=500);
}
static int parse_task_plan(void*p){(void)p;return scenario!=3;}
static void delay_ms1(unsigned ms){elapsed+=ms;assert(elapsed<=3000);}
static void run(void){
'''
suite=r'''
}
int main(void){
 assert(BASIC_MOTION_ONLY && NAV_DYNAMIC_QR_TEST && NAV_TASK_SCAN_ENABLED);
 assert(!MOTION_RAW_LOG_ACTIVE && !NAV_MOTION_STATION_VISION && !MOTION_CALIBRATION_MODE);
 for(joined=0;joined<2;joined++)for(scenario=0;scenario<5;scenario++){
  elapsed=sends=raw=displayed=task_plan_ready=qr_request_inflight=0;
  if(!setjmp(done))run();
  assert(raw==1 && sends==1); /* 到原料后不重复发起静态扫码，更不继续下一站。 */
  if(scenario<2){assert(!strcmp(ending,"QR TEST OK"));assert(displayed==1);}
  else if(scenario==3){assert(!strcmp(ending,"TASK INVALID"));}
  else{assert(!strcmp(ending,"QR TEST NO CODE"));assert(!displayed);}
  if(scenario==2)assert(elapsed==3000);
 }
 vision_online=0;raw=sends=0;
 if(!setjmp(done))run();
 assert(!strcmp(ending,"VISION OFFLINE") && !raw && !sends);
 puts("PASS actual QR test branch: both route forms, success/delay/invalid/error/timeout/offline");
}
'''
# 验证实际发车入口启用了请求，并且握手覆盖屏幕和实体按键，不误启用抓放。
start_at=source.index('uint8_t navigate_start_to_qr(const RouteConfig *config)\n{')
start=source[start_at:source.index('\nvoid raw_prefetch_first', start_at)]
assert start.count('#if NAV_TASK_SCAN_ENABLED')==2
assert "Serial_SendByte('q');" in start and "Serial_SendByte('1');" in start
assert '&& NAV_TASK_SCAN_ENABLED && !vision_online' in source
assert '(!NAV_TASK_SCAN_ENABLED || vision_online)' in source
serial=(ROOT/'firmware/system/Serial.c').read_text(encoding='utf8')
baud=serial.split('USART_InitStructure.USART_BaudRate = ',1)[1].split(';',1)[0]
suite=suite.replace(' assert(BASIC_MOTION_ONLY',f' assert(({baud})==115200U);\n assert(BASIC_MOTION_ONLY')
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
    p=Path(folder);c=p/'test.c';exe=p/'test.exe';c.write_text(prefix+body+suite,encoding='utf8')
    flags=profile_flags(p,NAV_DYNAMIC_QR_TEST=1,BASIC_MOTION_ONLY=1,NAV_MOTION_STATION_VISION=0,MOTION_CALIBRATION_ACTION=0)
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Ifirmware/app',*flags,str(c),'-lm','-o',str(exe)],cwd=ROOT,check=True)
    subprocess.run([str(exe)],check=True)
