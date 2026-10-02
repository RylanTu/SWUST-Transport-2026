"""Check QR/position UART ordering for early raw recognition."""
from source_for_tests import read_main
from pathlib import Path
import subprocess
import tempfile
ROOT = Path(__file__).resolve().parents[2]
MAIN = read_main(ROOT / 'firmware/app/main.c')
START = MAIN.index('static void raw_request_first(')
FUNC = MAIN[START:MAIN.index('static Station nav_arrival_target;', START)]
HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define SERIAL_MSG_TASK 'Q'
static uint8_t raw_prefetched_batch=255,task_plan_ready,qr_request_inflight=1;
static unsigned replies,clears,requests,parsed;
static int task_plan,match_stats;
static uint8_t command;
static int Serial_GetRxMessage(uint8_t type) {
    assert(type=='Q');
    if(replies) { --replies; return 1; }
    return 0;
}
static int parse_task_plan(int *plan) {
    (void)plan; assert(!clears); ++parsed; return 1;
}
static void safe_stop(const void *stats,const char *why)
{ (void)stats; (void)why; assert(0); }
static void Serial_ClearRxPacket(void) { ++clears; }
static void Serial_SendByte(uint8_t byte) { command=byte; ++requests; }
static void hmi_show_vision_state(const char *text) { (void)text; }
'''
SUITE = r'''
int main(void) {
    raw_request_first(0);
    assert(!requests && !clears && !task_plan_ready);
    replies=1; raw_request_first(0);
    assert(parsed==1 && clears==1 && requests==1 && command=='j');
    assert(task_plan_ready && !qr_request_inflight && raw_prefetched_batch==0);
    raw_request_first(0); /* Incoming position must survive later startup. */
    assert(clears==1 && requests==1);
    raw_prefetched_batch=255;
    raw_request_first(1);
    assert(command=='m' && requests==2 && parsed==1);
    puts("raw recognition: preserve QR, request once, retain prefetched position");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    source=Path(directory)/'request.c'; binary=Path(directory)/'request.exe'
    source.write_text(HARNESS+FUNC+SUITE,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',
                    str(source),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
