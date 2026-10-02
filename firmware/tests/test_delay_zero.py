"""Exercise the real TIM6 delay entry with a stopped timer and a zero wait."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]
s=(root/'firmware/system/delay/delay.c').read_bytes().decode('latin1')
start=s.index('void delay_ms1(unsigned int ms)')
function=s[start:s.index('uint8_t wait_ms(',start)]
harness='''
#include <assert.h>
#include <stdio.h>
struct Timer { unsigned int PSC,ARR,EGR,SR,CR1; } timer;
#define TIM6 (&timer)
'''
suite='''
int main(void) {
 timer.PSC=7;timer.ARR=8;timer.EGR=9;timer.SR=0;timer.CR1=0;
 delay_ms1(0);
 assert(timer.PSC==7 && timer.ARR==8 && timer.EGR==9 && timer.CR1==0);
 puts("Zero delay returns without starting or waiting for TIM6");
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 code=Path(d)/'delay.c';exe=Path(d)/'delay.exe'
 code.write_text(harness+function+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(code),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True,timeout=3)
