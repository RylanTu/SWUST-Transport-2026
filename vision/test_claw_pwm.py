"""Execute the actual register diagnostic without servo hardware."""
from source_for_tests import read_main, c_function
from pathlib import Path
import subprocess
import tempfile
import unittest


class ClawPWMTests(unittest.TestCase):
    def test_register_readback_detects_disabled_output_and_wrong_pin_mapping(self):
        source=read_main(Path(__file__).resolve().parents[1]/'firmware/app/main.c')
        start=source.index('const char *grip_pwm_readback(int selector)')
        helper=c_function(source,'grip_pwm_readback')
        program=r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
struct Timer {uint32_t PSC,ARR,CNT,CR1,CCER,CCR2;} timer;
struct GPIO {uint32_t MODER,AFR[2];} gpio;
struct Clock {uint32_t APB1ENR;} clock_regs;
#define TIM2 (&timer)
#define GPIOA (&gpio)
#define RCC (&clock_regs)
#define RCC_APB1ENR_TIM2EN 1
#define TIM_CR1_CEN 1
#define TIM_CCER_CC2E 16
static int running;
void delay_ms1(int ms){assert(ms==2);if(running)timer.CNT+=2000;}
''' + helper + r'''
int main(void){
 timer.PSC=83;timer.ARR=19999;timer.CR1=1;timer.CCER=16;timer.CCR2=500;
 gpio.MODER=2<<2;gpio.AFR[0]=1<<4;clock_regs.APB1ENR=1;
 assert(!strcmp(grip_pwm_readback(0),"P0500E1M2A1"));
 timer.CCR2=825;assert(!strcmp(grip_pwm_readback(0),"P0825E1M2A1"));
 clock_regs.APB1ENR=0;assert(!strcmp(grip_pwm_readback(0),"P0825E0M2A1"));
 clock_regs.APB1ENR=1;timer.CCER=0;assert(!strcmp(grip_pwm_readback(0),"P0825E0M2A1"));
 timer.CCER=16;gpio.AFR[0]=0;assert(!strcmp(grip_pwm_readback(0),"P0825E1M2A0"));
 assert(!strcmp(grip_pwm_readback(1),"S0083N19999"));
 running=1;assert(!strcmp(grip_pwm_readback(2),"TICK1"));
 running=0;assert(!strcmp(grip_pwm_readback(2),"TICK0"));
 assert(timer.CCR2==825&&timer.CR1==1&&timer.CCER==16&&gpio.AFR[0]==0&&gpio.MODER==8);
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as folder:
            code=Path(folder)/'pwm.c';binary=Path(folder)/'pwm.exe'
            code.write_text(program,encoding='utf-8')
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(code),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)
