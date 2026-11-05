"""离线执行 pid.c 的真实超时放行分支，不连接设备。"""
from pathlib import Path
import subprocess
import tempfile

root=Path(__file__).resolve().parents[2]
source=(root/'firmware/drivers/board/pid.c').read_text(encoding='utf8')
start=source.index('    if((v_x!=0 || v_y!=0) &&\n')
opening=source.index('{',start)
end=opening+1
depth=1
while depth:
    depth+=(source[end]=='{')-(source[end]=='}')
    end+=1
block=source[start:end]
program=r'''
#include <assert.h>
#include <stdio.h>
#include "robot_config.h"
#include "motion_status.h"
static unsigned diagnostics,raw,warnings;
static void PID_motion_diagnostics(void){++diagnostics;}
#define Serial_SendString(s) (++warnings)
#define motion_raw_control(a,b,c,d,e,f,g,h) (++raw)
int main(void){
  for(unsigned fresh=0;fresh<16;fresh++) for(unsigned heading=0;heading<2;heading++) {
    int v_x=1,v_y=0,route_path_active=0,route_path_face_heading=0;
    int position_finished=0,motion_error=MOTION_OK;
    unsigned stream_finish_feedback_mask=fresh;
    unsigned stream_finish_heading_ready=heading;
    (void)stream_finish_feedback_mask;(void)stream_finish_heading_ready;
    unsigned before=diagnostics;
''' + block + r'''
    assert(motion_error==MOTION_OK && !position_finished);
    assert(diagnostics==before+1 && raw==diagnostics && warnings==diagnostics);
  }
  puts("PASS: timeout continues for all feedback masks and heading states, failure remains logged");
}
'''
# 函数声明保持与工程一致，替换本测试桩的链接范围。
program=program.replace('static void PID_motion_diagnostics','void PID_motion_diagnostics')
with tempfile.TemporaryDirectory(dir=root/'tmp') as directory:
    path=Path(directory)
    (path/'test.c').write_text(program,encoding='utf8')
    subprocess.run(['gcc','-std=c99','-I',str(root/'firmware/app'),'-I',str(root/'firmware/drivers/board'),str(path/'test.c'),'-o',str(path/'test.exe')],check=True)
    subprocess.run([str(path/'test.exe')],check=True)
