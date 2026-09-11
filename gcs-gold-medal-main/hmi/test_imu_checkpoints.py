"""Compile and simulate the actual navigation IMU checkpoint code; no hardware."""
from pathlib import Path
import subprocess
import tempfile

BASE = Path(__file__).resolve().parents[1]
source = (BASE / 'yyb_stm32/USER/main.c').read_text(encoding='utf-8')
code = source[source.index('#define NAV_IMU_POLL_MS'):source.index('/* MOVING_CONTROL_TEST_BEGIN */')]
prefix = r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include <math.h>
#define TIM4 4
#define USART2 2
#define USART_IT_RXNE 1
#define DISABLE 0
#define ENABLE 1
static struct {float integral,error,lastError,output;} mypid;
static int match_stats, mode, command, peak, ticks, sequence;
static float yaw;
static uint32_t ChassisMillis(void) { return ticks; }
static const char *failure;
static jmp_buf stop;
static void TIM_Cmd(int a,int b) {(void)a;(void)b;}
static void USART_ITConfig(int a,int b,int c) {(void)a;(void)b;(void)c;}
static void change_A(int a) {(void)a;}
static void hmi_set_text(const char*a,const char*b) {(void)a;(void)b;}
static void car_move(int x,int y,int w) {
    (void)x;(void)y;command=w;if(abs(w)>peak)peak=abs(w);
}
static void delay_ms1(int ms) {
    ticks += ms;
    if(mode==1) yaw += 0.1f*ms;
    if(mode==2 || (mode==5 && abs(command)>=6)) yaw += command*0.002f*ms;
    while(yaw>180)yaw-=360;
    while(yaw< -180)yaw+=360;
    if(mode!=3 && !(mode==4 && ticks>700))sequence=ticks/100;
}
static uint32_t imu_read_yaw(float *value) {*value=yaw;return sequence;}
static void safe_stop(const int *stats,const char *reason) {
    (void)stats;command=0;failure=reason;longjmp(stop,1);
}
'''.replace('#include <stdio.h>', '#include <stdio.h>\n#include <stdlib.h>')
tests = r'''
#define CHECK(x) do {if(!(x)){printf("FAIL line %d\n",__LINE__);return 1;}} while(0)
static void reset(int m,float angle) {
    mode=m;yaw=angle;command=peak=ticks=sequence=0;failure=0;nav_yaw_zero=0;
}
int main(void) {
    CHECK(fabsf(nav_wrap_yaw(-358)-2)<0.001f);
    CHECK(fabsf(nav_wrap_yaw(358)+2)<0.001f);
    reset(0,37);if(!setjmp(stop))nav_heading_check(0,1);
    CHECK(!failure && fabsf(nav_yaw_zero-37)<0.001f && command==0);
    CHECK(ticks>=1300 && peak==0);
    reset(1,37);if(!setjmp(stop))nav_heading_check(0,1);
    CHECK(failure && !strcmp(failure,"IMU NOT STILL") && nav_yaw_zero==0);
    reset(3,0);if(!setjmp(stop))nav_turn(90);
    CHECK(failure && !strcmp(failure,"IMU NO DATA") && peak==0);
    reset(4,0);if(!setjmp(stop))nav_turn(90);
    CHECK(failure && !strcmp(failure,"IMU NO DATA") && command==0 && ticks<1100);
    reset(0,0);if(!setjmp(stop))nav_turn(90);
    CHECK(failure && !strcmp(failure,"IMU ALIGN FAIL") && peak<=150);
    reset(2,0);if(!setjmp(stop))nav_turn(90);
    CHECK(!failure && fabsf(yaw-90)<=1 && command==0 && peak<=150);
    CHECK(peak>40);
    reset(5,2);if(!setjmp(stop))nav_turn(0);
    CHECK(!failure && fabsf(yaw)<=1 && peak>=6);
    reset(2,179);if(!setjmp(stop))nav_turn(-179);
    CHECK(!failure && fabsf(nav_wrap_yaw(-179-yaw))<=1 && peak<10);
    reset(0,37);nav_yaw_zero=37;if(!setjmp(stop))nav_turn(0);
    CHECK(!failure && nav_yaw_zero==37 && peak==0);
    puts("PASS: wraparound, stationary startup, moving rejection, missing/stale frames, timeout, convergence, fixed world reference");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='transport-imu-') as folder:
    path = Path(folder)
    (path / 'test.c').write_text(prefix + code + tests, encoding='utf-8')
    subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror', '-O2', str(path / 'test.c'), '-o', str(path / 'test.exe')], check=True)
    subprocess.run([str(path / 'test.exe')], check=True, timeout=10)
