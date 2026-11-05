"""离线验证收尾去重；不接设备、不生成固件。"""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import prepare_test_headers
ROOT=Path(__file__).resolve().parents[2]
prepare_test_headers()
s=(ROOT/'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf8').split('int main(void)')[0]
s=s.replace('"../app/','"').replace('"../drivers/board/','"').replace('"../drivers/motor/','"../firmware/drivers/motor/')
s=s.replace('#include "../drivers/hmi_uart/optical_flow.h"','#include "optical_flow.h"')
s=s.replace('void chassis_position_tx_snapshot(', 'static unsigned fail_batch,partial_batch;\nvoid chassis_position_tx_snapshot(')
s=s.replace('out->batch=syncs;','out->batch=fail_batch ? 0 : syncs+(partial_batch && addr==3);')
s+=r'''
int main(void) {
 StreamFinishState state={0};
 for(unsigned i=0;i<4;i++) {stream_last[i]=100;stream_finish_error[i]=0;}
 stream_finish_send_targets(&state,25);assert(commands==4);
 for(unsigned i=0;i<20;i++)stream_finish_send_targets(&state,25);
 assert(commands==4); /* 完整新批次确认：保持，不重复FF触发。 */
 stream_last[2]++;stream_finish_send_targets(&state,25);assert(commands==8);
 stream_finish_send_targets(&state,25);assert(commands==8);
 for(unsigned i=0;i<4;i++)stream_finish_error[i]=20;
 state.velocity_valid_mask=15; /* 本用例有有效静止速度，允许升级限速。 */
 for(unsigned k=0;k<20;k++) {
  for(unsigned i=0;i<4;i++) {stream_finish_error[i]=k%2?200:-200;stream_finish_speed[i]=k%2?500:-500;}
  stream_finish_send_targets(&state,25);assert(commands==8);
 }
 uint16_t previous[4];memcpy(previous,state.requested_rpm,sizeof(previous));
 stream_last[0]++; /* 只有新终点才下发。 */
 stream_finish_send_targets(&state,25);assert(commands==12);
 for(unsigned i=1;i<4;i++)assert(state.requested_rpm[i]==previous[i]);
 stream_finish_send_targets(&state,25);assert(commands==12);
 fail_batch=1;stream_finish_send_targets(&state,25);assert(commands==16);
 stream_finish_send_targets(&state,25);assert(commands==20);
 fail_batch=0;partial_batch=1;stream_finish_send_targets(&state,25);assert(commands==24);
 partial_batch=0;stream_finish_send_targets(&state,25);assert(commands==28);
 stream_finish_send_targets(&state,25);assert(commands==28);
 memset(&state,0,sizeof(state));stream_finish_send_targets(&state,25);assert(commands==32);
 /* 真实发送入口：目标变化必须解除捕获，不能沿用旧目标的1RPM锁定。 */
 state.velocity_valid_mask=15;
 for(unsigned i=0;i<4;i++){stream_finish_error[i]=0;stream_finish_speed[i]=0;}
 unsigned held_commands=commands;
 stream_finish_send_targets(&state,25);assert(commands==held_commands);
 stream_last[0]+=100;stream_finish_error[0]=100;
 stream_finish_send_targets(&state,25);
 assert(!state.control.captured && commands==held_commands+4);
 puts("PASS: confirmed batch dedup, target/speed changes, failed/partial batch retries, new segment sends");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 c=Path(d)/'test.c';exe=Path(d)/'test.exe';c.write_text(s)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-sign-compare','-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),'-I'+str(ROOT/'firmware/drivers/hmi_uart'),'-I'+str(ROOT/'tmp'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
