"""验证实际配置、启动输出与插值初值同源，发车异步开爪。无设备I/O。"""
from pathlib import Path
import re
root=Path(__file__).resolve().parents[2]
cfg=(root/'firmware/app/robot_config.h').read_text(encoding='utf8')
main=(root/'firmware/app/main.c').read_text(encoding='utf8')
pwm=(root/'firmware/drivers/board/PWM.c').read_bytes().decode('latin1')
assert '#define GRIP_CLOSE_COMMAND_ANGLE_DEG 15.3f' in cfg
assert '#define GRIP_BOOT_ANGLE_DEG GRIP_CLOSE_COMMAND_ANGLE_DEG' in cfg
assert 'GRIP_OPEN_COMMAND_ANGLE_DEG = 60.2f' in cfg
assert 'placement_tray = {55.0f, 35, ARM_TRAY_YAW_DEG, 1}' in cfg
assert 'const int TRAY_PICKUP_LIFT_MM = 35;' in cfg
assert 'const int TRAY_DROPOFF_LIFT_MM = 30;' in cfg
assert 'zhuashou = {GRIP_BOOT_ANGLE_DEG, GRIP_BOOT_ANGLE_DEG, GRIP_BOOT_ANGLE_DEG,' in pwm
assert 'TIM_SetCompare2(TIM2, (uint16_t)(GRIP_BOOT_ANGLE_DEG / 270.0f * 2000.0f + 500.0f))' in pwm
assert 'set_zhuashou_Angle(GRIP_CLOSE_COMMAND_ANGLE_DEG,GRIP_CLOSE_TIME_MS)' in pwm
assert '#define GRIP_CLOSE_COMMAND_ANGLE GRIP_CLOSE_COMMAND_ANGLE_DEG' in main
from source_for_tests import c_function
restore=c_function(main,'start_projection_restore')
assert restore.index('if (!start_projection_pending) return;') < restore.index('grip_open_start();')
assert restore.count('grip_open_start();') == 1
assert 'zhuashou_start_angle' in c_function(main,'grip_open_start')
assert int(15.3/270*2000+500)==613
assert int(60.2/270*2000+500)==945 # 记录角度保留一位小数，输出与实测946us相差1us。
print('PASS: measured parameters, coherent boot PWM, asynchronous departure open')
