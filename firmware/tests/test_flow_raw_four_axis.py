"""验证当前原始采集配置的四段顺序、距离与仅一次发车握手。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
config = (ROOT / 'firmware/app/robot_config.h').read_text(encoding='utf8')
config = config.replace('../drivers/motor/car_xy_scale.h',
                        (ROOT / 'firmware/drivers/motor/car_xy_scale.h').as_posix())
source = (ROOT / 'firmware/app/main.c').read_text(encoding='utf8')
source = source[source.index('static void nav_distance_test_run(void)'):]
directions = re.search(r'static const int forward\[4\].*?;', source, re.S).group()
loop = re.search(r'for\(step=0;step<.*?;step\+\+\)', source).group()
index = re.search(r'index=FLOW_FORWARD_BACK_CALIBRATION.*?;', source).group()
handshake = re.search(r'if\(!FLOW_AXIS_AUTO_TEST.*?\)', source).group()
suite = r'''
#include <assert.h>
int main(void) {
    unsigned step,index,starts=0,legs=0;
    const int expected_f[4]={1600,-1600,0,0};
    const int expected_l[4]={0,0,-1600,1600};
    assert(FLOW_RAW_CAPTURE_MODE && FLOW_RAW_STRAIGHT_TEST);
    assert(!BASIC_MOTION_ONLY && NAV_DISTANCE_TEST_MODE);
    assert(FLOW_AXIS_AUTO_TEST && NAV_OPTICAL_FLOW_MODE==1);
    assert(NAV_DISTANCE_TEST_DIRECTION==0 && FLOW_RAW_LEG_PAUSE_MS==2000);
    DIRECTIONS
    LOOP {
        INDEX
        HANDSHAKE ++starts;
        assert(forward[index]*NAV_DISTANCE_TEST_DISTANCE_MM==expected_f[legs]);
        assert(lateral[index]*NAV_DISTANCE_TEST_DISTANCE_MM==expected_l[legs]);
        ++legs;
    }
    assert(legs==4 && starts==1);
}
'''
for key, value in [('DIRECTIONS', directions), ('LOOP', loop),
                   ('INDEX', index), ('HANDSHAKE', handshake)]:
    suite = suite.replace(key, value)
with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as directory:
    p = Path(directory)
    (p / 'test.c').write_text('#define ROBOT_CONFIG_DEFINE_PARAMETERS\n' + config + suite,
                            encoding='utf8')
    subprocess.run(['gcc', '-std=c99', str(p / 'test.c'), '-o', str(p / 'test.exe')], check=True)
    subprocess.run([str(p / 'test.exe')], check=True)
print('PASS: one start, forward/back/left/right 1600 mm, pause 2 s, flow record only')
