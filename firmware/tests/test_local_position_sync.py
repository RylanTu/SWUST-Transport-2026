"""Exercise production local diagonal speed allocation and all-wheel staging."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[2]
source=(root/'firmware/drivers/motor/yyb_move.c').read_text(encoding='utf-8')
start=source.index('void car_move_xy_position(')
function=source[start:source.index('//当y>0',start)]
harness=r'''
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include "car_xy_steps.h"
static unsigned staged,triggered;
static CarXYSteps expected;
static unsigned requested_speed;
static const uint8_t addr[4]={2,1,3,4},dir_positive[4]={0,1,0,1};
static void Emm_V5_Pos_Control(uint8_t a,uint8_t dir,uint16_t speed,uint8_t accel,
                              uint32_t pulses,bool absolute,bool sync) {
    assert(staged<4 && !triggered && a==addr[staged] && !absolute && sync && accel==230);
    int32_t value=expected.wheel[staged];
    assert(dir==(value<0 ? 1-dir_positive[staged]:dir_positive[staged]));
    assert(pulses==(uint32_t)abs(value));
    double ideal=(double)requested_speed*pulses/expected.longest;
    assert(speed>=1 && speed<=requested_speed && fabs(speed-ideal)<=1);
    ++staged;
}
static void delay_ms(unsigned n) {assert(n==5);}
static void delay_ms1(unsigned n) {assert(n==100);}
static void Emm_V5_Synchronous_motion(unsigned a) {assert(a==0 && staged==4);++triggered;}
static double car_move_delay(float mm,uint16_t a,uint16_t speed,uint8_t dir) {
    assert(mm>0 && a==230 && speed==requested_speed && dir==1);return 0;
}
'''
suite=r'''
static void check(float f,float l) {
    expected=car_xy_steps(f,l);requested_speed=60;staged=triggered=0;
    car_move_xy_position(f,l,230,60);
    assert(staged==4 && triggered==1);
}
int main(void) {
    check(100,30);check(-100,-30);check(30,-100);check(0,100);
    check(100,100*CAR_Y_PULSES_PER_MM/CAR_X_PULSES_PER_MM);
    puts("local position: proportional wheel speeds, reverse directions and zero-distance wheel staging passed");
}
'''
with tempfile.TemporaryDirectory() as directory:
    c=Path(directory)/'local.c';exe=Path(directory)/'local.exe'
    c.write_text(harness.replace('#include <stdint.h>','#include <stdint.h>\n#include <stdlib.h>')+function+suite,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(root/'firmware/drivers/motor'),str(c),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
