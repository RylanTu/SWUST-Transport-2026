"""执行真实主流程的两种编译分支；模拟外设，不连接设备。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function, read_main
from build_profile import profile_flags

ROOT=Path(__file__).resolve().parents[2]
source=read_main(ROOT/'firmware/app/main.c')
run=c_function(source,'robot_run')
harness=r'''
#include <assert.h>
#include <setjmp.h>
#include <stdint.h>
#include <string.h>
#include "robot_config.h"
#define SERIAL_MSG_TASK 1
#define QR_TIMEOUT_MS 25000
typedef int TaskPlan;
typedef int MatchStats;
static int route_config,vision_online=1,task_plan_ready,qr_request_inflight;
static TaskPlan task_plan; static MatchStats match_stats;
static struct {int integral;} mypid;
static unsigned n;static char events[64];static jmp_buf done;
static void record(char c){events[n++]=c;events[n]=0;}
static void robot_init_2026(void){}
static void start_projection_prepare(void){}
static int wait_route_config(void *p,int mode){(void)p;(void)mode;return 1;}
static void safe_stop(void *p,const char *msg){(void)p;assert(!strcmp(msg,"FINISHED"));longjmp(done,1);}
static void hmi_show_vision_state(const char *p){(void)p;}
static void hmi_show_stats(void *p,const char *s){(void)p;(void)s;}
static void hmi_show_task(void *p){(void)p;}
static void hmi_command(const char *p){(void)p;}
static int navigate_start_to_qr(void *p){(void)p;record('Q');return 0;}
static void Serial_ClearRxPacket(void){}
static void Serial_SendByte(char c){assert(c=='1'||c=='c');}
static void navigate_qr_to_raw(void *p){(void)p;record('R');}
static int wait_serial_message(int a,int b,int c){(void)a;(void)b;(void)c;return 1;}
static int parse_task_plan(void *p){(void)p;return 1;}
static void raw_request_first(int b){assert(b==0);record('r');}
static void raw_prefetch_first(int b){assert(b==0);record('p');}
static int collect_batch(int b,void *p,void *s){(void)p;(void)s;record(b?'2':'1');return 1;}
static void navigate_raw_to_rough(void *p){(void)p;record('G');}
static int process_rough(int b,void *p,void *s){(void)p;(void)s;record(b?'b':'a');return 1;}
static void navigate_rough_to_temp(void *p){(void)p;record('T');}
static int place_first_batch(void *p,void *s){(void)p;(void)s;record('F');return 1;}
static void navigate_temp_to_raw(void *p){(void)p;record('R');}
static int stack_second_batch(void *p,void *s){(void)p;(void)s;record('S');return 1;}
static void navigate_temp_to_start(void *p){(void)p;record('H');}
'''
tail=r'''
int main(void){
 if(!setjmp(done))robot_run();
#if NAV_PRELOADED_PLACE_TEST
 assert(!strcmp(events,"QRpGaTFRGbTSH"));
#else
 assert(!strcmp(events,"QRrp1GaTFR2GbTSH"));
#endif
 return 0;
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
    p=Path(folder);c=p/'flow.c';exe=p/'flow.exe'
    c.write_text(harness+run+tail,encoding='utf8')
    for enabled in (0,1):
        flags=profile_flags(p,NAV_PRELOADED_PLACE_TEST=enabled,BASIC_MOTION_ONLY=0,
            MOTION_CALIBRATION_ACTION=0,NAV_RAW_PICK_TEST=0)
        subprocess.run(['gcc','-std=c99','-Wall','-Werror','-Wno-unused-function',
            '-I'+str(ROOT/'firmware/app'),*flags,str(c),'-lm','-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
print('PASS: mode 1 preserves both batches and preparation, skips only raw collections; mode 0 retains full flow')
