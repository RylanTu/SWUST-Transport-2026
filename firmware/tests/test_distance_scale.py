"""Check position targets use axis scale divided by the 2.500 baseline."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
fixture=(ROOT/'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf-8')
fixture=fixture[:fixture.index('int main(void)')]
fixture=fixture.replace('"../app/', '"').replace('"../drivers/board/', '"')
suite=r'''
static void translation(int direction,int lateral) {
    double scale=lateral?NAV_LATERAL_DISTANCE_SCALE:NAV_FORWARD_DISTANCE_SCALE;
    double duration=1000*scale*80/100;
    unsigned total=(unsigned)round(duration);
    assert(fabs(total-duration)<=.501);
    assert(chassis_stream_begin());
    for(unsigned t=0;t<total;t+=NAV_HEADING_CONTROL_PERIOD_MS)
        chassis_stream_output(lateral?direction*100:0,lateral?0:direction*100,0,t,total,0,0);
    double baseline=lateral?CAR_X_PULSES_PER_MM:CAR_Y_PULSES_PER_MM;
    double pulses=(double)direction*100*total/200.0*baseline;
    double calibrated_pulses=direction*1000*baseline*(scale/2.5);
    assert(fabs(pulses-calibrated_pulses)<3); /* Integer millisecond duration. */
    for(unsigned i=0;i<4;i++) {
        int mixing=lateral && (i==1 || i==2)?-1:1;
        assert(fabs(stream_travel[i]-mixing*pulses)<.01);
        assert(fabs(stream_last[i]-(stream_origin[i]+stream_sign[i]*mixing*pulses))<.51);
    }
    /* There is only one axis coefficient, shared by duration and pulse targets. */
    assert(fabs(1000*(lateral?NAV_POSITION_LATERAL_PULSES_PER_MM:NAV_POSITION_FORWARD_PULSES_PER_MM)-calibrated_pulses*direction)<.01);
}
int main(void) {
    translation(1,0);translation(-1,0);translation(1,1);translation(-1,1);
    assert(chassis_stream_begin());
    for(unsigned t=0;t<123;t+=NAV_HEADING_CONTROL_PERIOD_MS) chassis_stream_output(0,100,0,t,123,0,0);
    assert(fabs(stream_travel[0]-100*123/200.0*CAR_Y_PULSES_PER_MM)<.01);
    for(unsigned i=0;i<4;i++) actual[stream_address[i]-1]=(int32_t)round(stream_last[i]*65536.0/NAV_POSITION_PULSES_PER_REV);
    assert(chassis_stream_finish());
    puts("scale / 2.500 -> baseline pulses: both signs/axes, changed scales and partial final tick passed");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
    c=Path(d)/'scale.c';c.write_text(fixture+suite,encoding='utf-8')
    cases = [(f,l,['-DNAV_RATIO_TEST_MODE=0']) for f,l in [('2.440f','2.590f'),('2.500f','2.500f'),
                                 ('2.550f','2.590f'),('3.000f','2.750f')]]
    # Test mode ignores old coefficient overrides and uses baseline pulses.
    cases.append(('9.000f','8.000f',['-DNAV_RATIO_TEST_MODE=1']))
    for forward,lateral,extra_flags in cases:
        exe=Path(d)/'scale.exe'
        subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',
            f'-DNAV_FORWARD_DISTANCE_SCALE={forward}',f'-DNAV_LATERAL_DISTANCE_SCALE={lateral}',
            *extra_flags,'-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(c),'-lm','-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
