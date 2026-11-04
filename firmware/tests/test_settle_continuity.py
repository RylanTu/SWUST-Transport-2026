"""执行生产位置流：接管、微小目标变化、每轮斜率和真实纠偏时基。无设备访问。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import prepare_test_headers

ROOT = Path(__file__).resolve().parents[2]
prepare_test_headers()
fixture = (ROOT/'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf8').split('int main(void)')[0]
fixture = fixture.replace('"../app/', '"').replace('"../drivers/board/', '"')
suite = r'''
static unsigned callback_time,callbacks;
static int check_callback_clock(void) {
 unsigned now=pwm_sample_millis();
 assert(stream_finish_heading_elapsed_ms==now-callback_time);
 assert(stream_finish_heading_elapsed_ms>0);
 callback_time=now;callbacks++;return 1;
}
int main(void) {
 /* 接管最近完整同步批次，不使用实测速度重种子，也不先强制1RPM。 */
 {
  StreamFinishState st={0};const uint16_t last[4]={12,10,8,6};
  syncs=1;commands=4;
  for(unsigned i=0;i<4;i++) {
   commanded_speed[stream_address[i]-1]=last[i];
   stream_last[i]=100;stream_finish_error[i]=100;stream_finish_speed[i]=NAN;
  }
  stream_finish_send_targets(&st,25);
  for(unsigned i=0;i<4;i++)assert(st.control.previous_rpm[i]>=last[i]-6);
 }
 for(unsigned tick=20;tick<=35;tick+=5) {
  ChassisPositionSettle c={0};double e[4]={100,100,100,100};
  double v[4]={-1000,-1000,-1000,-1000};uint16_t rpm[4];
  chassis_settle_feedback_speeds(&c,e,v,0,tick,rpm);assert(rpm[0]==1);
  chassis_settle_feedback_speeds(&c,e,v,15,tick,rpm);
  assert(rpm[0]<=1+ceil(NAV_POSITION_FINISH_ACCEL_RPM_S*tick/1000.0));
  /* 真正发送入口，改变1脉冲不能重新按实测速度初始化。 */
  StreamFinishState st={0};const uint16_t initial[4]={2,2,2,2};
  chassis_settle_begin(&st.control,initial);
  st.control_target_valid=1;st.velocity_valid_mask=15;
  for(unsigned i=0;i<4;i++) {
   st.control_target[i]=100;stream_last[i]=101;
   stream_finish_error[i]=100;stream_finish_speed[i]=-1000;
  }
  stream_finish_send_targets(&st,tick);
  assert(st.control.previous_rpm[0]<=2+ceil(NAV_POSITION_FINISH_ACCEL_RPM_S*tick/1000.0));
  /* 包络不变但误差分配改变：最终四轮升降幅度都受约束。 */
  const uint16_t old[4]={2,30,30,30};chassis_settle_begin(&c,old);
  double re[4]={64,240,240,240},rv[4]={-1371,0,0,0};
  chassis_settle_feedback_speeds(&c,re,rv,15,tick,rpm);
  assert(rpm[0]<=2+ceil(NAV_POSITION_FINISH_ACCEL_RPM_S*tick/1000.0));
  /* 亚RPM预算跨调用保留；零耗时不得凭整数取整偷偷加速。 */
  for(unsigned k=0;k<100;k++) {
   uint16_t before[4];memcpy(before,rpm,sizeof(rpm));
   chassis_settle_feedback_speeds(&c,re,rv,15,0,rpm);
   assert(!memcmp(before,rpm,sizeof(rpm)));
  }
 }
 /* 实测速度异常大/无效也不能覆盖已有命令限速。 */
 for(unsigned valid=0;valid<=15;valid+=15) {
  ChassisPositionSettle c={0};const uint16_t old[4]={12,10,8,6};uint16_t rpm[4];
  double e[4]={100,100,100,100},v[4]={1e9,-1e9,NAN,0};
  chassis_settle_begin(&c,old);chassis_settle_feedback_speeds(&c,e,v,valid,25,rpm);
  for(unsigned i=0;i<4;i++)assert(rpm[i]<=old[i]+3 && rpm[i]>=fmax(1,old[i]-6));
  assert(!c.captured);
 }
 /* 真实输出函数使用实际经过时间；行驶期仍保持原20/25ms规划。 */
 for(unsigned dt=20;dt<=35;dt+=5) {
  assert(chassis_stream_begin());stream_finishing=1;
  stream_finish_heading_elapsed_ms=dt;
  for(unsigned k=0;k<10;k++)chassis_stream_output(0,0,6,0,NAV_HEADING_CONTROL_PERIOD_MS,0,0,0);
  assert(fabs(fabs(stream_travel[0])-6*3200*dt*10/60000.0)<1e-6);
  double before=stream_travel[0];stream_finish_heading_elapsed_ms=251;
  chassis_stream_output(0,0,6,0,NAV_HEADING_CONTROL_PERIOD_MS,0,0,0);
  assert(stream_travel[0]==before); /* 超长调度间断不补积压纠偏。 */
 }
 /* 真实finish循环给回调的间隔，包括uint32回绕。 */
 for(unsigned wrap=0;wrap<2;wrap++) {
  waited_ms=wrap?UINT32_MAX-100:1000;
  assert(chassis_stream_begin());callback_time=waited_ms;callbacks=0;
  stream_hold_heading=check_callback_clock;
  assert(chassis_stream_finish());assert(callbacks>1);
 }
 puts("PASS: initial invalid/valid, one-pulse retarget, wheel redistribution, zero-time, jumps, actual dt and wrap");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
    p=Path(d);(p/'test.c').write_text(fixture+suite,encoding='utf8')
    for tick in (20,25):
        subprocess.run(['gcc','-std=c99','-Wall','-Werror','-Wno-unused-function','-Wno-sign-compare',
                        f'-DNAV_HEADING_CONTROL_PERIOD_MS={tick}', '-I'+str(ROOT/'firmware/app'),
                        '-I'+str(ROOT/'firmware/drivers/board'),str(p/'test.c'),
                        str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'test.exe')],check=True)
        subprocess.run([str(p/'test.exe')],check=True)
