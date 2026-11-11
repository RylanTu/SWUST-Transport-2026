"""回库统计页与实际累计值；无屏幕/电机I/O。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import read_main, c_function

ROOT = Path(__file__).resolve().parents[2]
s = read_main(ROOT/'firmware/app/main.c')
run = c_function(s, 'robot_run')
finish = run[run.rindex('navigate_temp_to_start(&route_config);'):]
assert 'click b36' not in finish
assert finish.index('hmi_show_stats') < finish.index('hmi_command("page 2")') < finish.index('safe_stop')
harness = r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
typedef struct {uint8_t grasp_ok,rough_place_ok,temp_flat_ok,stack_ok,current_stage;} MatchStats;
static char hmi_display_buffer[100],commands[1024];
static void HMISends(char *s){strcat(commands,s);strcat(commands,"\n");}
static void HMISendb(unsigned char b){assert(b==255);}
'''
suite = r'''
int main(void){
 MatchStats full={12,6,3,3,0},partial={7,3,3,0,0},zero={0};
 hmi_show_stats(&full,"FINISHED");
 assert(strstr(commands,"page2.t40.txt=\"12\""));
 assert(strstr(commands,"page2.t41.txt=\"12\""));
 assert(strstr(commands,"page2.t42.txt=\"FINISHED\""));
 commands[0]=0;hmi_show_stats(&partial,"TEST");
 assert(strstr(commands,"page2.t40.txt=\"7\""));
 assert(strstr(commands,"page2.t41.txt=\"6\""));
 commands[0]=0;hmi_show_stats(&zero,0);
 assert(strstr(commands,"page2.t40.txt=\"0\""));
 puts("PASS: final page 2, global counters, full/partial/zero actual totals");
}
'''
with tempfile.TemporaryDirectory() as d:
    c=Path(d)/'display.c'; exe=Path(d)/'display.exe'
    c.write_text(harness+c_function(s,'hmi_set_text')+c_function(s,'hmi_show_stats')+suite,encoding='utf8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(c),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
