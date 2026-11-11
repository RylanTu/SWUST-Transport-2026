"""原地试抓入口/底盘禁动回归；仅编译运行宿主测试，不连接硬件。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / 'firmware/app/main.c').read_text(encoding='utf8')
entry = c_function(source, 'robot_run')
assert entry.index('#if STATIC_RAW_PICK_DEBUG_MODE') < entry.index('start_projection_prepare();')
chassis = c_function(source, 'dual_calibration_chassis')
# 在访问IMU或调用底盘控制之前，拒绝所有非查询操作。
guard = chassis[chassis.index('#if STATIC_RAW_PICK_DEBUG_MODE'):chassis.index('#endif')+6]
with tempfile.TemporaryDirectory() as folder:
    p = Path(folder)
    # 测试静态分支，不要求日常运行模式始终开启它。仅生成宿主测试头文件。
    config = (ROOT/'firmware/app/robot_config.h').read_text(encoding='utf8')
    config = config.replace('#define STATIC_RAW_PICK_DEBUG_MODE 0', '#define STATIC_RAW_PICK_DEBUG_MODE 1')
    (p/'robot_config.h').write_text(config, encoding='utf8')
    (p/'test.c').write_text('''
#include <assert.h>
#include <string.h>
#include "robot_config.h"
#if !STATIC_RAW_PICK_DEBUG_MODE || !DUAL_CAMERA_CALIBRATION_MODE || !PLACEMENT_CALIBRATION_MODE
#error wrong_static_mode
#endif
#if MOTION_CALIBRATION_MODE || FLOW_RAW_CAPTURE_MODE
#error conflicting_mode
#endif
const char *check(char op) {
''' + guard + '''
return "QUERY";
}
int main(void) {
assert(!strcmp(check('X'),"CHASSIS LOCK"));
assert(!strcmp(check('Y'),"CHASSIS LOCK"));
assert(!strcmp(check('W'),"CHASSIS LOCK"));
assert(!strcmp(check('I'),"QUERY"));
return 0;
}
''', encoding='utf8')
    subprocess.run(['gcc', '-I'+str(ROOT/'firmware/app'), str(p/'test.c'), '-o', str(p/'test.exe')], check=True)
    subprocess.run([str(p/'test.exe')], check=True)
print('static mode: entry priority, active flags and chassis guard passed')
