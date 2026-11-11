"""执行实际独立升降分支及基准函数，验证轴隔离和10mm限步；无硬件。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function

root = Path(__file__).resolve().parents[2]
source = (root/'firmware/app/main.c').read_text(encoding='utf8')
motor = (root/'firmware/drivers/motor/yyb_move.c').read_text(encoding='utf8')
branch = source[source.index("else if(op=='e' && value==0)"):source.index("else if(op=='q' && value==0)")]
code = r'''
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
#define RAW_DEBUG_LIFT_MAX_MM 135
static float current_pos=73.5f,current_pos1=22;
static int lift_mm=0,lift_only_ready=0,prepared=0,baseline_lift_mm=-1,moves=0,busy=0;
static int yuantai_motion_done(void){return !busy;}
static int arm_axes_motion_done(void){return !busy;}
static void delay_ms1(int ms){(void)ms;}
static double shengjiang_control(int target,int speed,int accel){
 assert(speed==300 && accel==100);assert(target-current_pos1<=10 && target-current_pos1>=-10);
 current_pos1=target;moves++;return 0;
}
''' + c_function(motor, 'arm_adopt_lift_position') + '\nstatic const char *run(char op,int value){const char *status="RANGE";if(0){}\n' + branch + r'''
return status;}
int main(void){
 assert(!strcmp(run('e',0),"LIFT UNSET"));
 assert(!strcmp(run('l',10),"RANGE") && moves==0);
 assert(!strcmp(run('e',1),"DONE"));
 assert(current_pos==73.5f && current_pos1==0 && !prepared && moves==0);
 assert(!strcmp(run('l',130),"RANGE") && moves==0);
 for(int target=10;target<=130;target+=10)assert(!strcmp(run('l',target),"DONE"));
 assert(moves==13 && lift_mm==130 && current_pos==73.5f && !prepared);
 assert(!strcmp(run('e',0),"L130"));
 assert(!strcmp(run('l',145),"RANGE") && moves==13);
 busy=1;assert(!strcmp(run('e',1),"RANGE"));assert(lift_mm==130);
 puts("PASS: lift-only home, no push/yaw, 13 bounded steps, travel/busy guards");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
    p=Path(folder)
    (p/'test.c').write_text(code,encoding='utf8')
    subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c99',str(p/'test.c'),'-o',str(p/'test.exe')],check=True)
    subprocess.run([str(p/'test.exe')],check=True)
