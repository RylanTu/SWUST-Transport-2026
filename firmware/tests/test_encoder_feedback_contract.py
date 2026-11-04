"""只编译并运行主机模型：无串口/CAN/设备访问，不生成或烧录固件。"""
from pathlib import Path
import subprocess
import tempfile

from source_for_tests import prepare_test_headers
from build_profile import profile_flags

ROOT = Path(__file__).resolve().parents[2]
prepare_test_headers()
fixture = (ROOT / 'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf8').split('int main(void)')[0]
fixture = fixture.replace('"../app/', '"').replace('"../drivers/board/', '"')
fixture = fixture.replace('static int32_t actual[4];', '''static int32_t actual[4];
static uint32_t receipt[4];
static unsigned explicit_stamp,advance_after_snapshot;''')
fixture = fixture.replace(
    '{ *stamp=pwm_sample_millis();return chassis_position_snapshot(addr,position); }',
    '''{
        uint32_t seq=chassis_position_snapshot(addr,position);
        *stamp=explicit_stamp?receipt[addr-1]:pwm_sample_millis();
        /* 原子快照返回之后CAN立即更新：调用方不能重新读序号拼接旧位置。 */
        if(advance_after_snapshot) {actual[addr-1]+=65536;sequence[addr-1]++;}
        return seq;
    }''')

suite = r'''
static void history_contract(void)
{
    WheelFeedbackHistory h={0};double p[4]={0},value;
    assert(!wheel_history_at(&h,0,0,&value));
    wheel_history_push(&h,100,p);
    for(unsigned i=0;i<4;i++) p[i]=(i+1)*100;
    wheel_history_push(&h,200,p);
    for(unsigned i=0;i<4;i++) {
        assert(wheel_history_at(&h,150,i,&value));assert(value==(i+1)*50);
    }
    assert(!wheel_history_at(&h,99,0,&value));
    assert(!wheel_history_at(&h,201,0,&value));
    assert(!wheel_history_at(&h,150,4,&value));
    p[0]=200;wheel_history_push(&h,200,p);assert(h.count==2);
    assert(wheel_history_at(&h,150,0,&value)&&value==100);
    memset(&h,0,sizeof(h));p[0]=0;wheel_history_push(&h,UINT32_MAX-9,p);
    p[0]=20;wheel_history_push(&h,10,p);
    assert(wheel_history_at(&h,0,0,&value)&&value==10);
    for(unsigned i=0;i<80;i++) {p[0]=i;wheel_history_push(&h,100+i*20,p);}
    assert(h.count==WHEEL_HISTORY_CAPACITY);
    assert(!wheel_history_at(&h,100,0,&value));
    assert(wheel_history_at(&h,1670,0,&value)&&value==78.5);
}
static void startup_contract(void)
{
    waited_ms=100;explicit_stamp=1;advance_after_snapshot=1;
    for(unsigned i=0;i<4;i++) {actual[i]=65536;receipt[i]=90;sequence[i]=10;}
    assert(chassis_stream_begin());
    for(unsigned i=0;i<4;i++) {
        assert(stream_origin[i]==3200 && stream_sequence[i]==11);
        assert(stream_sample_tick[i]==90); /* 不能冒充刚刚收到。 */
    }
    advance_after_snapshot=0;
    for(unsigned i=0;i<4;i++) receipt[i]=0;
    waited_ms=1000;
    assert(!chassis_stream_begin()); /* 新序号携带旧时间也不能成为起点。 */
    explicit_stamp=0;assert(chassis_stream_begin());
}
static void alignment_contract(void)
{
    double p[4]={0};
    memset(&stream_history,0,sizeof(stream_history));
    wheel_history_push(&stream_history,100,p);
    for(unsigned i=0;i<4;i++) p[i]=200;
    wheel_history_push(&stream_history,200,p);
    explicit_stamp=1;
    for(unsigned i=0;i<4;i++) {
        unsigned address=stream_address[i]-1;
        receipt[address]=125+i*10;sequence[address]++;
        actual[address]=0;
    }
    waited_ms=200;stream_update_feedback();
    assert(stream_follow_valid_mask==15);
    for(unsigned i=0;i<4;i++) assert(stream_follow_error[i]==50+20*i);
    /* 再次读同一反馈不能把比较时刻推进到当前200ms。 */
    stream_update_feedback();assert(stream_follow_error[0]==50);
    receipt[1]=99;sequence[1]++;stream_update_feedback();
    assert(!(stream_follow_valid_mask&1) && isnan(stream_follow_error[0]));
    receipt[1]=205;sequence[1]++;stream_update_feedback();
    assert(!(stream_follow_valid_mask&1)); /* 到达时刻晚于历史末端，不向未来外推。 */
    wheel_history_push(&stream_history,220,p);stream_update_feedback();
    assert((stream_follow_valid_mask&1) && stream_follow_error[0]==200);
    explicit_stamp=0;
}
static void heading_preview_contract(void)
{
    for(int direction=-1;direction<=1;direction+=2)
    for(int yaw=-3;yaw<=3;yaw+=6) {
        assert(chassis_stream_begin());
        double seed[4]={direction,direction,direction,direction};
        double future[4]={5*direction,5*direction,5*direction,5*direction};
        double dt=NAV_HEADING_CONTROL_PERIOD_MS;
        double forward=direction*dt/200*CAR_Y_PULSES_PER_MM;
        double rotation=yaw*3200*dt/60000;
        double step[4]={forward-rotation,forward+rotation,forward-rotation,forward+rotation};
        wheel_preview_begin(&stream_wheel_preview,seed,(float)dt);
        wheel_preview_append(&stream_wheel_preview,future,150);
        stream_wheel_preview_valid=1;
        chassis_stream_output(0,(float)direction,(float)yaw,0,1000,0,0,0);
        assert(stream_wheel_preview.clipped==15);
        for(unsigned i=0;i<4;i++) {
            unsigned address=stream_address[i]-1;
            assert(stream_wheel_preview.offset[i]==0);
            assert(stream_wheel_preview.horizon_ms[i]==dt);
            assert(fabs(stream_travel[i]-step[i])<1e-6); /* 本周期未丢失。 */
            assert(fabs(target[address]-stream_nominal_position[i])<=.5);
            unsigned base=(unsigned)fmax(1,ceil(fabs(step[i])*60000/dt/3200));
            unsigned expected=wheel_preview_limit(stream_nominal_position[i],stream_actual_position[i],
                stream_origin[i],(float)dt,base,1,3200,NAV_POSITION_CATCHUP_MAX_RPM);
            assert(commanded_speed[address]==expected);
        }
        /* 下一周期仍可重新预览，不把一次航向冲突永久锁存。 */
        wheel_preview_begin(&stream_wheel_preview,seed,(float)dt);
        wheel_preview_append(&stream_wheel_preview,future,150);
        stream_wheel_preview_valid=1;
        chassis_stream_output(0,200*direction,0,(unsigned)dt,1000,0,0,0);
        assert(!stream_wheel_preview.clipped);
        for(unsigned i=0;i<4;i++) assert(stream_wheel_preview.offset[i]==future[i]);
    }
}
int main(void)
{
    history_contract();startup_contract();alignment_contract();heading_preview_contract();
    puts("PASS: atomic start, receipt alignment, delayed/duplicate/out-of-range samples, wrap, common heading preview, exact intermediate targets/RPM");
}
'''

with tempfile.TemporaryDirectory() as directory:
    path = Path(directory)
    source = path / 'encoder_contract.c'
    source.write_text(fixture + suite, encoding='utf8')
    for tick in (20, 25):
        exe = path / 'encoder_contract.exe'
        subprocess.run(['gcc', '-std=c99', '-Wall', '-Werror', '-Wno-unused-function',
                        '-Wno-unused-variable', f'-DNAV_HEADING_CONTROL_PERIOD_MS={tick}',
                        *profile_flags(directory, FLOW_TEST_MODE=0), str(source), '-lm', '-o', str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
