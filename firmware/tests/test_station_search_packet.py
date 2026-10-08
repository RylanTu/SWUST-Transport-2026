"""Parse production two-ring search packets for both axes and signs."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
p=ROOT/('firmware/app/robot_navigation.c' if (ROOT/'firmware/app/robot_navigation.c').exists() else 'firmware/app/main.c')
s=p.read_text(encoding='utf-8');a=s.index('static uint8_t station_search_distance(');b=s.index('static uint8_t station_align_line(',a)
fixture=r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static uint8_t Serial_RxPacket[16];
static uint8_t vision_position_valid(void) {
 for(unsigned i=0;i<8;i++) if(Serial_RxPacket[i]<'0' || Serial_RxPacket[i]>'9') return 0;
 return 1;
}
'''
suite=r'''
int main(void) {
 float distance;uint8_t vertical;
 const char *valid[]={"000000003S+0944","000000003S-0944","000000003V+1417","000000003V-1417"};
 for(unsigned i=0;i<4;i++) {
  memcpy(Serial_RxPacket,valid[i],15);
  assert(station_search_distance(&distance,&vertical));
  assert(vertical==(i>=2));
  assert(fabsf(distance-(i%2?-1:1)*(i>=2?141.7f:94.4f))<.01);
 }
 const char *bad[]={"000000003Q+0944","000000003V?1417","000000003V+14a7","000000003V+0000","000000002V+1417","x00000003V+1417"};
 for(unsigned i=0;i<6;i++) {memcpy(Serial_RxPacket,bad[i],15);assert(!station_search_distance(&distance,&vertical));}
 puts("pair seek parser: S lateral / V vertical, both signs, invalid/zero packets rejected");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 c=Path(d)/'seek.c';c.write_text(fixture+s[a:b]+suite,encoding='utf-8');exe=Path(d)/'seek.exe'
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(c),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
