"""PC9 and screen launch use the same route snapshot and handshake."""
from pathlib import Path
import subprocess
import re
import tempfile
root = Path(__file__).resolve().parents[2]
code = (root / 'firmware/app/main.c').read_text(encoding='utf-8')
section = code.index('路线确认、发车与陀螺仪标定')
state = code[code.index('typedef struct', section):code.index('} PrestartState;') + len('} PrestartState;')]
start = re.search(r'static uint8_t prestart_receive\([^;]+\)\n\{', code).start()
state += '\n' + code[start:code.index('/* PRESTART_TEST_END */')]
header = (root / 'firmware/drivers/vision_uart/uart6_ckp.h').read_text()
packet = header[header.index('typedef struct'):header.index('} HMI_RoutePacket;') + len('} HMI_RoutePacket;')]
harness = r"""
#include <stdint.h>
#include <assert.h>
#include <string.h>
static struct { uint8_t valid,zone; uint16_t sequence; uint32_t mask; } nav_mission;
static uint8_t nav_prepare_mission(uint8_t zone,uint32_t mask,uint16_t seq) {
 nav_mission.valid=1;nav_mission.zone=zone;nav_mission.mask=mask;nav_mission.sequence=seq;return 1;
}
#define NAV_MASK_ALL 0x1fffffU
"""
suite = r"""
static void configure(PrestartState *s) {
 HMI_RoutePacket p={0}; memset(s,0,sizeof(*s));
 p.kind=1;p.start_zone=2;p.sequence=7;p.obstacle_mask=1U<<20;
 assert(prestart_receive(s,&p)==1);
}
static uint8_t press(PrestartState *s) {
 assert(prestart_tick(s,0)==255);
 assert(prestart_tick(s,1)==255);assert(prestart_tick(s,1)==255);
 return prestart_tick(s,1);
}
int main(void) {
 PrestartState physical,screen;HMI_RoutePacket p;
 configure(&physical);configure(&screen);
 p=screen.current;p.kind=3;p.token=screen.nonce;
 assert(prestart_receive(&screen,&p)==3);
 assert(press(&physical)==3);
 assert(physical.waiting && !physical.started);
 assert(physical.nonce==screen.nonce);
 for(int i=0;i<10;++i)assert(prestart_tick(&physical,1)==255);
 p.kind=2;assert(prestart_receive(&physical,&p)==4);
 assert(prestart_receive(&screen,&p)==4);
 assert(physical.started && screen.started);
 configure(&physical);physical.confirmed=0;
 assert(press(&physical)==6 && !physical.started);
 configure(&physical);nav_mission.mask=0;
 assert(press(&physical)==255 && !physical.waiting && !physical.started);
 configure(&physical);
 /* A held button at power-on must be released before it can launch. */
 for(int i=0;i<5;++i)assert(prestart_tick(&physical,1)==255);
 assert(press(&physical)==3);
 for(int i=0;i<150;++i)prestart_tick(&physical,0);
 assert(!physical.started && !physical.confirmed && physical.reply==5);
 return 0;
}
"""
with tempfile.TemporaryDirectory(prefix='physical-start-') as directory:
 source=Path(directory)/'test.c';binary=Path(directory)/'test.exe'
 source.write_text(harness+packet+state+suite)
 subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c99','-Wall','-Wextra','-Werror',str(source),'-o',str(binary)],check=True)
 subprocess.run([str(binary)],check=True)
print('PC9/screen start equivalence, debounce, route validation and timeout passed')
