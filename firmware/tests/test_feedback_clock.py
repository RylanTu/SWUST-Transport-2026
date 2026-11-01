"""回归：停车纠偏的计划时间归零，不得造成三个车轮反馈误报。"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
fixture = (ROOT / 'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf-8')
prefix = fixture[:fixture.index('int main(void)')]
suite = r'''
int main(void) {
    unsigned before;
    waited_ms=1000;
    assert(chassis_stream_begin());
    for(unsigned i=0;i<4;i++) ++sequence[i];
    chassis_stream_output(0,0,0,1000,1000,0,0,0);
    /* Only one new reply arrives before the finish-heading callback. */
    ++sequence[stream_address[0]-1];
    waited_ms+=50;
    before=stream_feedback_stale;
    chassis_stream_output(0,0,1,0,NAV_HEADING_CONTROL_PERIOD_MS,0,0,0);
    assert(stream_feedback_stale==before);
    /* Real elapsed silence must still be detected, regardless of plan time. */
    respond=0;
    stream_update_feedback(pwm_sample_millis()); /* Consume the final queued reply. */
    waited_ms+=NAV_POSITION_FEEDBACK_STALE_MS+1;
    chassis_stream_output(0,0,1,0,NAV_HEADING_CONTROL_PERIOD_MS,0,0,0);
    assert(stream_feedback_stale==before+4);
    /* The monotonic uint32 clock may wrap without generating a false alarm. */
    respond=1;waited_ms=UINT32_MAX-100;
    assert(chassis_stream_begin());
    waited_ms+=200;before=stream_feedback_stale;
    chassis_stream_output(0,0,0,0,50,0,0,0);
    assert(stream_feedback_stale==before);
    puts("PASS: finish clock reset, real stale feedback and uint32 wrap");
}
'''
with tempfile.TemporaryDirectory() as d:
    src = Path(d) / 'feedback_clock.c'
    exe = Path(d) / 'feedback_clock.exe'
    src.write_text(prefix + suite, encoding='utf-8')
    subprocess.run(['gcc', '-std=c99', '-I'+str(ROOT/'firmware/tests'),
                    '-I'+str(ROOT/'firmware/app'), str(src),
                    str(ROOT/'firmware/app/robot_parameters.c'), '-lm', '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
