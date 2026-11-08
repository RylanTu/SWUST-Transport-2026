"""回库/换向零速收尾：禁止再发位置目标或调用航向纠偏。"""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import prepare_test_headers
root=Path(__file__).resolve().parents[2]
prepare_test_headers()
s=(root/'firmware/tests/chassis_position_stream_test.c').read_text()
s=s[:s.index('int main(void)')].replace('"../app/','"').replace('"../drivers/board/','"')
s+=r'''
static int forbidden_heading(void){assert(0);return 0;}
int main(void){
 assert(chassis_stream_begin());
 stream_last[0]+=100; /* 未到位仍只能零速，不能反向补齐。 */
 stream_hold_heading=forbidden_heading;
 stream_finish_zero_only=1;
 unsigned before=commands,brakes=zero_batch,waited=waited_ms;
 assert(chassis_stream_finish()==2);
 assert(commands==before && zero_batch>brakes);
 assert(!stream_stop_verified && !stream_finish_zero_only && !stream_carry_valid);
 assert(waited_ms==waited && !stream_active);
 puts("PASS: zero-only finish has no correction or wait, does not claim verified stop");
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);c=p/'zero.c';exe=p/'zero.exe';c.write_text(s)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-sign-compare','-I'+str(root/'firmware/app'),'-I'+str(root/'firmware/drivers/board'),str(c),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
