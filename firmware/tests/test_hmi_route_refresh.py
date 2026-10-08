"""Unchanged heartbeats must not repaint; start handshake retries remain active."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[2]
s=(root/'firmware/app/main.c').read_text(encoding='utf-8')
a=s.index('static uint8_t hmi_route_reply_valid;')
b=s.index('/* CAL_BRIDGE_TEST_BEGIN',a)
function=s[a:b]
harness=r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef struct {
 struct { uint16_t sequence; uint8_t start_zone; uint32_t obstacle_mask; } current;
 uint16_t nonce; uint8_t reply;
} PrestartState;
static struct { uint8_t valid; uint32_t preview; } nav_mission;
static unsigned fields, redraws;
static void hmi_number(const char *name,uint32_t value) {(void)name;(void)value;fields++;}
static void hmi_command(const char *command) {if(!strcmp(command,"page 0"))return;assert(!strcmp(command,"click b25,1"));redraws++;}
"""
suite=r"""
int main(void) {
 PrestartState state={0};state.current.start_zone=1;state.reply=1;
 nav_mission.valid=1;nav_mission.preview=123;
 hmi_prestart_reply(&state);assert(redraws==1 && fields==6);
 for(unsigned i=0;i<20;i++)hmi_prestart_reply(&state);
 assert(redraws==1 && fields==6);
 nav_mission.preview=124;hmi_prestart_reply(&state);assert(redraws==2);
 state.current.sequence++;hmi_prestart_reply(&state);assert(redraws==3);
 state.reply=3;hmi_prestart_reply(&state);hmi_prestart_reply(&state);assert(redraws==5);
 state.reply=4;hmi_prestart_reply(&state);hmi_prestart_reply(&state);assert(redraws==6);
 hmi_route_reply_valid=0;hmi_prestart_reply(&state);assert(redraws==7);
 puts("HMI refresh: duplicate heartbeat suppressed, changed route/new screen acknowledged, start retry preserved");
}
"""
with tempfile.TemporaryDirectory() as directory:
 c=Path(directory)/'refresh.c';exe=Path(directory)/'refresh.exe'
 c.write_text(harness+function+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
