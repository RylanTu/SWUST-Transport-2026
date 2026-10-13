"""Exercise the production wheel map and require a single shared trigger."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[2]
source=(root/'firmware/drivers/motor/yyb_move.c').read_text(encoding='utf-8')
start=source.index('void car_move(int')
function=source[start:source.index('//输入为x轴',start)]
harness=r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
static int a=230;
static unsigned queued,triggers;
static int expected[4];
static const unsigned addresses[4]={2,1,3,4};
static const unsigned negative_dir[4]={1,0,1,0};
static void Emm_V5_Vel_Control(unsigned addr,unsigned dir,unsigned speed,unsigned accel,bool sync) {
    assert(queued<4 && !triggers && sync);
    assert(addr==addresses[queued] && accel==230);
    int value=expected[queued];
    assert(speed==(unsigned)(value<0 ? -value:value));
    assert(dir==(value<0 ? negative_dir[queued]:1-negative_dir[queued]));
    queued++;
}
static void delay_ms(unsigned ms) {assert(ms==1 && queued>0 && !triggers);}
static void Emm_V5_Synchronous_motion(unsigned addr) {
    assert(addr==0 && queued==4 && !triggers);triggers++;
}
"""
suite=r"""
static void check(int x,int y,int w) {
    expected[0]=x+y-w;expected[1]=-x+y+w;
    expected[2]=-x+y-w;expected[3]=x+y+w;
    queued=triggers=0;car_move(x,y,w);
    assert(queued==4 && triggers==1);
}
int main(void) {
    check(0,200,0);check(0,-200,0);check(200,0,0);check(-200,0,0);
    check(80,100,15);check(0,0,50);check(0,0,-50);check(0,0,0);
    puts("four-wheel velocity: directions, PID mix and stop staged before one shared trigger passed");
}
"""
with tempfile.TemporaryDirectory() as directory:
    c=Path(directory)/'sync.c'; exe=Path(directory)/'sync.exe'
    c.write_text(harness+function+suite,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(c),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
