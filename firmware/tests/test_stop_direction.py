"""实际输出与规划方向分离，复现末拍微小反向PID，确保不误触发超调制动。"""
from pathlib import Path
import tempfile,subprocess
from source_for_tests import prepare_test_headers
root=Path(__file__).resolve().parents[2]
prepare_test_headers()
s=(root/'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf8').split('int main(void)')[0]
s=s.replace('"../app/','"').replace('"../drivers/board/','"')
s=s.replace('"../drivers/','"'+(root/'firmware/drivers').as_posix()+'/')
s+=r'''
int main(void) {
 for(unsigned tick=20;tick<=25;tick+=5) for(int sign=-1;sign<=1;sign+=2) {
  assert(chassis_stream_begin());
  double planned[4]={-.45*sign,.45*sign,.45*sign,-.45*sign};
  stream_record_planned_direction(planned);
  wheel_preview_begin(&stream_wheel_preview,planned,tick);
  stream_wheel_preview_valid=1;
  double rotation=(.45+.00889)*sign;
  chassis_stream_output(-.45*sign*200/tick/CAR_X_PULSES_PER_MM,0,
      rotation*60000/tick/3200,0,tick,0,0,0);
  /* 第三轮实际本拍已被PID变成反向，但它的规划方向不能被覆盖。 */
  assert(stream_travel[2]*sign<0);
  assert(stream_motion_direction[2]==sign);
  StreamFinishState finish={0};
  stream_finish_feedback_mask=15;stream_finish_ready_mask=0;
  for(unsigned i=0;i<4;i++) stream_finish_error[i]=30*stream_motion_direction[i];
  unsigned old=commands;
  stream_finish_drive(&finish,25,1,1);
  assert(!finish.zero_speed_sent && commands==old+4);
  /* 真正的超调仍要触发制动。 */
  stream_finish_error[2]=-30*stream_motion_direction[2];
  stream_finish_drive(&finish,25,1,1);assert(finish.zero_speed_sent);
 }
 assert(chassis_stream_begin());
 double forward[4]={1,1,1,1},reverse[4]={-1,1,1,1},zero[4]={0};
 stream_record_planned_direction(forward);assert(stream_motion_direction[0]==1);
 stream_record_planned_direction(reverse);assert(stream_motion_direction[0]==-1);
 stream_record_planned_direction(zero);assert(stream_motion_direction[0]==-1);
 stream_finishing=1;stream_record_planned_direction(forward);
 assert(stream_motion_direction[0]==-1);
 puts("PASS: tiny reverse correction cannot flip stop direction; true planned reversal and overshoot preserved (20/25 ms)");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
 c=Path(folder)/'test.c';exe=Path(folder)/'test.exe';c.write_text(s,encoding='utf8')
 subprocess.run(['gcc','-std=c99',str(c),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
