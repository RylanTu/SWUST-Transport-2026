"""Compile the production retry wrapper: repeat once, then continue."""
from source_for_tests import read_main
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
main = read_main(ROOT / 'firmware/app/main.c')
wrapper = main[main.index('/* ALIGN_STATION_RETRY_BEGIN */'):
               main.index('/* ALIGN_STATION_RETRY_END */')]
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "robot_config.h"
#define YAW_PROCESS_CENTER_ANGLE_DEG 180
static void move_all(float p,int ps,int pa,float l,int ls,int la,float y,int ys) {(void)p;(void)ps;(void)pa;(void)l;(void)ls;(void)la;(void)y;(void)ys;}
static unsigned calls,retries,skips;
static uint8_t results[2],expected_coarse,expected_fine;
static uint8_t align_station_once(uint8_t coarse,uint8_t fine) {
    assert(calls<2 && coarse==expected_coarse && fine==expected_fine);
    return results[calls++];
}
static void hmi_show_vision_state(const char *state) {
    if(!strcmp(state,"ALIGN RETRY"))++retries;
    else if(!strcmp(state,"ALIGN SKIP GO"))++skips;
    else assert(0);
}
'''
suite = r'''
static void check(uint8_t coarse,uint8_t fine) {
    expected_coarse=coarse;expected_fine=fine;
    calls=retries=skips=0;results[0]=1;results[1]=0;
    assert(align_station(coarse,fine)==1);
    assert(calls==1 && retries==0 && skips==0);
    calls=retries=skips=0;results[0]=0;results[1]=1;
    assert(align_station(coarse,fine)==1);
    assert(calls==2 && retries==1 && skips==0);
    calls=retries=skips=0;results[0]=results[1]=0;
    assert(align_station(coarse,fine)==1);
    assert(calls==2 && retries==1 && skips==1);
}
int main(void) {
    check('7','8');check('9','0');
    puts("station alignment: first success, retry success and two failures all continue; maximum two rounds");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    source = Path(directory) / 'retry.c'
    binary = Path(directory) / 'retry.exe'
    source.write_text(harness + wrapper + suite, encoding='utf-8')
    subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror',
                    '-I'+str(ROOT/'firmware/app'),str(source),str(ROOT/'firmware/app/robot_parameters.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
