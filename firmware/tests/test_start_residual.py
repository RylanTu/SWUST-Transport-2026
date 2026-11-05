"""纯离线编译真实输出函数，验证跨段小残差不丢失、不重复、不产生起步阶跃。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import prepare_test_headers

root = Path(__file__).resolve().parents[2]
prepare_test_headers()
fixture = (root/'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf8').split('int main(void)')[0]
fixture = fixture.replace('"../app/', '"').replace('"../drivers/board/', '"')
fixture = fixture.replace('"../drivers/', '"'+(root/'firmware/drivers').as_posix()+'/')
test = r'''
int main(void) {
    for(unsigned lateral=0;lateral<2;lateral++) {
    for(unsigned duration=437;duration<=1437;duration+=1000) {
        for(int direction=-1;direction<=1;direction+=2) {
            stream_carry_valid=1;
            for(unsigned i=0;i<4;i++) {
                actual[stream_address[i]-1]=65536;
                stream_carry_stopped[i]=3200;
                stream_carry_endpoint[i]=3200+(i%2 ? -6:6);
            }
            assert(chassis_stream_begin());
            assert(!stream_carry_valid);
            double sum=0;
            for(unsigned t=0;t<duration;t+=NAV_HEADING_CONTROL_PERIOD_MS) {
                double dt=fmin(NAV_HEADING_CONTROL_PERIOD_MS,duration-t);
                sum+=direction*dt*(lateral ? CAR_X_PULSES_PER_MM:CAR_Y_PULSES_PER_MM);
                chassis_stream_output(lateral ? direction*200:0,lateral ? 0:direction*200,0,t,duration,0,0,0);
                double w=stream_carry_progress(t+dt,duration);
                for(unsigned i=0;i<4;i++) {
                    double axis=lateral && (i==1 || i==2) ? -1:1;
                    double expected=3200+stream_sign[i]*axis*sum+(i%2 ? -6:6)*w;
                    assert(fabs(stream_last[i]-expected)<=.501);
                    assert(stream_speed[i]<220); /* 没有高增益追赶速度突变。 */
                }
                if(!t) assert(w<.01);
            }
            for(unsigned i=0;i<4;i++) {
                double axis=lateral && (i==1 || i==2) ? -1:1;
                assert(fabs(stream_last[i]-(stream_carry_endpoint[i]+stream_sign[i]*axis*sum))<=.501);
            }
            /* 尚未停稳的段不能把旧残差再次传给下一段。 */
            assert(chassis_stream_begin());
            for(unsigned i=0;i<4;i++) assert(stream_start_residual[i]==0);
        }
    }
    }
    /* 真实停稳验收只保存一次小残差，下一段实际原点保持不变。 */
    stream_carry_valid=0;
    assert(chassis_stream_begin());
    for(unsigned i=0;i<4;i++) stream_last[i]=3206;
    assert(chassis_stream_finish());assert(stream_carry_valid);
    assert(chassis_stream_begin());
    for(unsigned i=0;i<4;i++) {
        assert(stream_origin[i]==3200);
        assert(stream_start_residual[i]==6);
    }
    stream_carry_valid=1;
    stream_carry_endpoint[0]=4000;
    assert(chassis_stream_begin());
    for(unsigned i=0;i<4;i++) assert(stream_start_residual[i]==0);
    stream_carry_valid=1;respond=0;
    assert(!chassis_stream_begin());assert(!stream_carry_valid);
    puts("start residual: continuous targets, both directions, short/fractional tail, invalidation passed");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
    source=Path(folder)/'test.c'
    source.write_text(fixture+test,encoding='utf8')
    exe=Path(folder)/'test.exe'
    subprocess.run(['gcc','-std=c99','-O2','-Wno-unused-function',str(source),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
