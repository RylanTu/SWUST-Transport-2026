from build_profile import profile_flags
"""纯导航走完整两批路线，不进入视觉任务解析或抓放分支。"""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
ROOT=Path(__file__).resolve().parents[2]
source=(ROOT/'firmware/app/main.c').read_text(encoding='utf8')
function=c_function(source,'robot_run')
prefix=r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <setjmp.h>
#include <stdio.h>
#include "robot_config.h"
#undef BASIC_MOTION_ONLY
#define BASIC_MOTION_ONLY 1
typedef struct {int unused;} TaskPlan;
typedef struct {int unused;} MatchStats;
typedef struct {int start_zone,obstacle_mask;} RouteConfig;
static TaskPlan task_plan;
static MatchStats match_stats;
static RouteConfig route_config={2,0};
static struct {float integral;} mypid;
static unsigned count;
static int joined=1;
static jmp_buf done;
static void robot_init_2026(void){}
static void start_projection_prepare(void){}
static int wait_route_config(RouteConfig *cfg,int start){assert((cfg->start_zone==1 || cfg->start_zone==2) && start);return 1;}
static void hmi_show_vision_state(const char *s){assert(strcmp(s,"MOTION ONLY")==0);}
static void safe_stop(MatchStats *s,const char *msg){(void)s;assert(strcmp(msg,"ROUTE TEST DONE")==0);longjmp(done,1);}
static int navigate_start_to_qr(const RouteConfig *cfg){assert((cfg->start_zone==1 || cfg->start_zone==2) && count++==0);return joined;}
static void navigate_qr_to_raw(const RouteConfig *cfg){(void)cfg;assert(!joined && count==1);}
static void navigate_raw_to_rough(const RouteConfig *cfg){(void)cfg;assert(count==1 || count==4);++count;}
static void navigate_rough_to_temp(const RouteConfig *cfg){(void)cfg;assert(count==2 || count==5);++count;}
static void navigate_temp_to_raw(const RouteConfig *cfg){(void)cfg;assert(count++==3);}
static void navigate_temp_to_start(const RouteConfig *cfg){(void)cfg;assert(count++==6);}
'''
suite=r'''
int main(void){
 for(route_config.start_zone=1;route_config.start_zone<=2;route_config.start_zone++)
 for(route_config.obstacle_mask=0;route_config.obstacle_mask<=512;route_config.obstacle_mask+=512)
 for(joined=0;joined<=1;joined++){
  count=0;if(!setjmp(done))robot_run();assert(count==7);
 }
 puts("PASS: pure navigation completes both batches and return, joined/split QR route; no vision or grasp dependencies");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as temp:
 p=Path(temp);c=p/'nav.c';exe=p/'nav.exe';c.write_text(prefix+function+suite,encoding='utf8')
 subprocess.run(['gcc']+profile_flags(temp)+['-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'firmware/app'),str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
