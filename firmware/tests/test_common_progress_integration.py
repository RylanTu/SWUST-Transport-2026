"""执行生产位置流：接管、微小目标变化、每轮斜率和真实纠偏时基。无设备访问。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import prepare_test_headers

ROOT = Path(__file__).resolve().parents[2]
prepare_test_headers()
fixture = (ROOT/'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf8').split('int main(void)')[0]
fixture = fixture.replace('"../app/', '"').replace('"../drivers/board/', '"')
from source_for_tests import c_function
pid=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf8')
setup=r'''
#include "chassis_progress.h"
#undef MOTION_RAW_LOG_ACTIVE
#define MOTION_RAW_LOG_ACTIVE 0
static uint32_t motion_tick_ms=20,plan_tick_ms,real_time,delay_time=1600;
static float vx=100,vy=0;
static ChassisProgress common_progress;
static unsigned common_active;
static double common_fraction;
'''
suite=setup+c_function(pid,'navigation_common_step')+r'''
int main(void) {
 assert(chassis_stream_begin());chassis_progress_reset(&common_progress);
 for(unsigned k=0;k<100;k++) {
  waited_ms+=20;real_time=0;
  for(unsigned i=0;i<4;i++) {
   /* 已对齐名义位置稳步推进，一轮持续落后，其他轮跟随。 */
   stream_nominal_position[i]=k*100;
   actual[stream_address[i]-1]=(int32_t)((k*100-(i==0?1000:0))*65536.0/3200);
   sequence[stream_address[i]-1]++;
  }
  navigation_common_step();
  assert(plan_tick_ms>=10 && plan_tick_ms<=20);
 }
 assert(common_active && common_progress.rate==0.5);
 /* 结束后新动作重置，无旧段倍率继承。 */
 chassis_progress_reset(&common_progress);common_fraction=0;
 assert(common_progress.rate==1);
 puts("PASS: production common-step and encoder-history integration");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
    p=Path(d);(p/'test.c').write_text(fixture+suite,encoding='utf8')
    for tick in (20,25):
        subprocess.run(['gcc','-std=c99','-Wall','-Werror','-Wno-unused-function','-Wno-sign-compare',
                        f'-DNAV_HEADING_CONTROL_PERIOD_MS={tick}', '-DNAV_ENCODER_COMMON_PROGRESS=1', '-I'+str(ROOT/'firmware/app'),
                        '-I'+str(ROOT/'firmware/drivers/board'),str(p/'test.c'),
                        str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'test.exe')],check=True)
        subprocess.run([str(p/'test.exe')],check=True)
