"""检查首批抓取入口边界；仅源码检查，不连接设备、不证明运动可执行。"""
from pathlib import Path

root = Path(__file__).resolve().parents[2]
source = (root / 'firmware/app/main.c').read_text(encoding='utf8')
config = (root / 'firmware/app/robot_config.h').read_text(encoding='utf8')
entry = source[source.index('#if BASIC_MOTION_ONLY\n    /* Use'):]
preflight = entry[:entry.index('#if NAV_DYNAMIC_QR_TEST')]
assert 'route_config.start_zone != 2' in preflight
assert '!vision_online' in preflight
assert '!placement_tray.confirmed' in preflight
pick = entry[entry.index('#if NAV_RAW_PICK_TEST\n    if (!task_plan_ready)'):]
pick = pick[:pick.index('#else')]
assert pick.index('!task_plan_ready') < pick.index('collect_batch(0,')
assert 'RAW B1 ERR' in pick and 'RAW PICK DONE' in pick
assert 'navigate_' not in pick
# 限位已测为200mm，启用首批试抓，默认二号。
assert '#define NAV_RAW_PICK_TEST 1' in config
assert '#define DUAL_CAMERA_CALIBRATION_MODE 0' in config
assert 'state.current.start_zone=NAV_RAW_PICK_TEST ? 2 : 1;' in source
print('PASS: raw pick route scope (source checks only)')
