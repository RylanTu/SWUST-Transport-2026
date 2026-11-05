"""停车阶段回归：超调、零速丢失重试、制动锁定和停稳事实。仅运行主机模型。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import prepare_test_headers
root=Path(__file__).resolve().parents[2]
prepare_test_headers()
fixture=(root/'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf8').split('int main(void)')[0]
fixture=fixture.replace('"../app/','"').replace('"../drivers/board/','"')
fixture=fixture.replace('"../drivers/','"'+(root/'firmware/drivers').as_posix()+'/')
fixture=fixture.replace('static void car_move(int x,int y,int w){assert(!x && !y && !w);++zero_batch;}',
    'static unsigned brake_requests,drop_brake; static void car_move(int x,int y,int w){assert(!x && !y && !w);++brake_requests;if(!drop_brake)++zero_batch;}')
suite=r'''
int main(void){
 StreamFinishState state={0};
 for(unsigned i=0;i<4;i++) {stream_last[i]=100;stream_finish_error[i]=30;stream_motion_direction[i]=1;}
 stream_finish_feedback_mask=15;stream_finish_error[0]=-20;
 stream_finish_ready_mask=0;drop_brake=1;
 stream_finish_drive(&state,25,1,1);
 assert(commands==0 && state.zero_speed_sent && brake_requests==1 && !state.brake_confirmed);
 waited_ms=100;stream_finish_drive(&state,25,1,1);
 assert(brake_requests==2 && !state.brake_confirmed);
 drop_brake=0;waited_ms=200;stream_finish_drive(&state,25,1,1);
 stream_finish_drive(&state,25,1,1);assert(state.brake_confirmed);
 unsigned requests=brake_requests;
 waited_ms=400;stream_finish_drive(&state,25,1,1);assert(brake_requests==requests);
 puts("PASS: overshoot brakes four wheels; failed zero request retries, confirmed zero deduplicates");
 int32_t endpoint=stream_last[0];
 stream_finishing=1;stream_finish_heading_elapsed_ms=25;
 chassis_stream_output(0,0,30,0,25,0,0,0);
 assert(stream_last[0]==endpoint);
 stream_last[0]+=10;stream_finish_ready_mask=14;
 stream_finish_drive(&state,25,0,1);
 assert(state.zero_speed_sent && commands==0);
 puts("PASS: heading output and target changes cannot restart FD after braking");
 /* 旧/重复回复不能证明停稳。 */
 stream_finish_feedback_mask=15;stream_finish_quiet_mask=15;
 for(unsigned i=0;i<4;i++)state.received[i]=400;
 assert(!stream_finish_stopped(&state,400));
 waited_ms=600;assert(!stream_finish_stopped(&state,600));
 for(unsigned i=0;i<4;i++)state.received[i]=600;
 assert(stream_finish_stopped(&state,600));
 stream_finish_heading_ready=0;stream_finish_flow_ready=1;
 assert(!stream_finish_is_stable(&state,600));
 puts("PASS: fresh low-speed window is required; stopped does not mean position or heading accepted");
}

'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
    c=Path(folder)/'review.c';exe=Path(folder)/'review.exe'
    c.write_text(fixture+suite,encoding='utf8')
    subprocess.run(['gcc','-std=c99',str(c),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
