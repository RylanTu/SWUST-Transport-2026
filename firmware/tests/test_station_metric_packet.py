"""在主机编译实际解码与等待函数，验证毫米协议及错误/超时诊断。无硬件。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function

root = Path(__file__).resolve().parents[2]
source = (root/'firmware/app/main.c').read_text(encoding='utf8')
code = r'''
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <assert.h>
#include <math.h>
#define SERIAL_MSG_ERROR 'E'
static unsigned char Serial_RxPacket[15];
static int qr_request_inflight,station_prefetched_command,mode,sent;
static char log_line[160];
static void Serial_ClearRxPacket(void){memset(Serial_RxPacket,0,15);}
static void Serial_SendByte(char c){(void)c;sent++;}
static void delay_ms1(int ms){(void)ms;}
static void hmi_show_vision_state(const char*s){(void)s;}
static void Serial_Printf(char*f,...){va_list ap;va_start(ap,f);vsnprintf(log_line,160,f,ap);va_end(ap);}
static int Serial_GetRxMessage(int type){
 if(mode==1 && type=='E'){memcpy(Serial_RxPacket,"STATION UNSTABL!",15);return 1;}
 return mode==2 && type=='P';
}
''' + c_function(source, 'station_decode_offset') + c_function(source, 'wait_serial_message') + r'''
int main(void){
 float x,y;
 memcpy(Serial_RxPacket,"500650192B+0000",15);station_decode_offset(0,&x,&y);
 assert(fabsf(x-.6f)<.0001f && fabsf(y-1.9f)<.0001f);
 memcpy(Serial_RxPacket,"460053002B+0000",15);station_decode_offset(0,&x,&y);
 assert(x==-40 && y==30);
 memcpy(Serial_RxPacket,"000099992B+0000",15);station_decode_offset(0,&x,&y);
 assert(x==-500 && fabsf(y-499.9f)<.001f);
 memcpy(Serial_RxPacket,"031702402A+0000",15);station_decode_offset(0,&x,&y);
 assert(fabsf(x-1.1805555f)<.0001f && y>2);
 memcpy(Serial_RxPacket,"095505192A+0000",15);station_decode_offset(1,&x,&y);
 assert(x==0 && y==0);
 mode=1;assert(!wait_serial_message('7','P',20));assert(strstr(log_line,"POSITION:ERROR:STATION UNSTABL\n"));
 mode=0;assert(!wait_serial_message('7','P',20));assert(strstr(log_line,"POSITION:TIMEOUT"));
 mode=2;assert(wait_serial_message('7','P',20));assert(sent==3);
 puts("PASS: metric/legacy decode, explicit error, actual timeout, successful reply");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
    p = Path(folder)
    (p/'test.c').write_text(code, encoding='utf8')
    subprocess.run(['D:/mingw64/bin/gcc.exe', '-std=c99', str(p/'test.c'), '-lm', '-o', str(p/'test.exe')], check=True)
    subprocess.run([str(p/'test.exe')], check=True)
