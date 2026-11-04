"""Raw-material communication regressions without cameras or serial devices."""
from source_for_tests import read_main, c_function
import ast
from pathlib import Path
import subprocess
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]

class RawWaitTests(unittest.TestCase):
    def test_raw_frame_errors_and_resolution(self):
        from vision_targets import read_raw_frame
        from recognition import RecognitionError
        camera=Mock();camera.isOpened.return_value=True
        for ok,frame,error in ((False,None,'FRAME ERROR'),(True,SimpleNamespace(shape=(900,1600,3)),'RAW FRAME SIZE')):
            camera.read.return_value=(ok,frame)
            with self.assertRaisesRegex(RecognitionError,error):read_raw_frame(camera)
        frame=SimpleNamespace(shape=(480,640,3));camera.read.return_value=(True,frame)
        self.assertIs(read_raw_frame(camera),frame)

    def test_firmware_raw_waits_beyond_20_seconds_but_errors_stop(self):
        code = read_main(ROOT/'firmware/app/main.c')
        start = code.index('uint8_t wait_serial_message(', code.index('void hmi_show_vision_point'))
        end = code.index('uint8_t vision_query(', start)
        function = c_function(code, 'wait_serial_message')
        stubs = r"""
#include <stdint.h>
#include <assert.h>
#define SERIAL_MSG_ERROR 69
uint8_t Serial_RxFlag, Serial_RxType;
static uint8_t qr_request_inflight,station_prefetched_command;
static unsigned ticks, ready_at, error_at, timed_out;
void Serial_ClearRxPacket(void) { ticks=0; Serial_RxFlag=0; Serial_RxType=0; timed_out=0; }
void Serial_SendByte(uint8_t c) {(void)c;}
uint8_t Serial_GetRxMessage(uint8_t t) {return t==SERIAL_MSG_ERROR ? Serial_RxFlag : ticks>=ready_at;}
uint8_t Serial_GetRxFlag(void) {Serial_RxFlag=0;return 1;}
void hmi_show_vision_state(const char *s) {if(s[4]=='T') timed_out=1;}
void delay_ms1(unsigned ms) {(void)ms;if(++ticks==error_at){Serial_RxFlag=1;Serial_RxType=69;}assert(ticks<3000);}
"""
        suite = r"""
int main(void) {
 const char raw[]="jklmno";unsigned i;
 for(i=0;i<6;i++) {ready_at=2100;error_at=0;assert(wait_serial_message(raw[i],80,20000)==1);assert(ticks==2100);}
 ready_at=9999;error_at=2100;assert(wait_serial_message('j',80,20000)==0);assert(ticks==2100);
 ready_at=2100;error_at=0;assert(wait_serial_message('7',80,20000)==0);assert(timed_out && ticks==2000);
 ready_at=2100;assert(wait_serial_message('h',83,20000)==0);assert(timed_out && ticks==2000);
 return 0;
}
"""
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder)/'raw.c'
            output = Path(folder)/'raw.exe'
            source.write_text(stubs+function+suite, encoding='utf-8')
            subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror', str(source), '-o', str(output)], check=True)
            subprocess.run([str(output)], check=True)

if __name__ == '__main__':
    unittest.main()
