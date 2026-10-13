"""Verify production route ACKs do not reload pages or repaint on heartbeats."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
source=ROOT/('firmware/app/robot_startup.c' if (ROOT/'firmware/app/robot_startup.c').exists() else 'firmware/app/main.c')
s=source.read_text(encoding='utf-8')
a=s.index('static void hmi_prestart_reply(const PrestartState *s)\n{');b=s.index('/* CAL_BRIDGE_TEST_BEGIN',a)
function=s[a:b]
fixture=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef struct { uint16_t sequence;uint8_t start_zone;uint32_t obstacle_mask; } HMI_RoutePacket;
typedef struct { HMI_RoutePacket current;unsigned nonce,reply; } PrestartState;
static struct {unsigned valid,preview;} nav_mission;
static uint8_t hmi_route_reply_valid;
static uint32_t hmi_route_reply_snapshot[6];
static unsigned commands,numbers;
static void hmi_command(const char *s) {assert(!strncmp(s,"click b25,1",11));++commands;}
static void hmi_number(const char *s,uint32_t value) {(void)s;(void)value;++numbers;}
'''
suite=r'''
int main(void) {
 PrestartState s={{1,2,4},7,1};nav_mission.valid=1;nav_mission.preview=8;
 hmi_prestart_reply(&s);assert(commands==1 && numbers==6);
 hmi_prestart_reply(&s);assert(commands==1 && numbers==6);
 s.reply=3;hmi_prestart_reply(&s);hmi_prestart_reply(&s);assert(commands==3);
 s.reply=1;hmi_prestart_reply(&s);assert(commands==4);
 nav_mission.preview=16;hmi_prestart_reply(&s);assert(commands==5);
 hmi_route_reply_valid=0;hmi_prestart_reply(&s);assert(commands==6);
 puts("screen ACK: no page reload, no duplicate heartbeat repaint, repeated start handshake retained");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 c=Path(d)/'ack.c';c.write_text(fixture+function+suite,encoding='utf-8');exe=Path(d)/'ack.exe'
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
