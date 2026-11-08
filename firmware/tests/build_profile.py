"""测试专用构建配置：隔离试验模式，不改变任何路线、补偿或控制参数。"""

from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]


def profile_flags(directory, **switches):
    """强制先包含临时配置；同时作用于被测函数和 robot_parameters.c。"""
    values = dict(FLOW_RAW_CAPTURE_MODE=0, FLOW_RAW_STRAIGHT_TEST=0, MOTION_RAW_LOG_ENABLED=0,
                  MOTION_ROUTE_TURN_CASE=0)
    values.update(switches)
    # 旧回归显式指定MODE/ITEM时隔离新的用户入口；新入口测试应显式传ACTION。
    if ('MOTION_CALIBRATION_MODE' in switches or 'MOTION_CALIBRATION_ITEM' in switches) and 'MOTION_CALIBRATION_ACTION' not in switches:
        values['MOTION_CALIBRATION_ACTION'] = 255
    text = (ROOT / "firmware/app/robot_config.h").read_text(encoding="utf-8")
    for name, value in values.items():
        text, count = re.subn(
            r"(?m)^#define " + name + r" [^\n]*",
            "#define %s %s" % (name, value),
            text,
            count=1,
        )
        if count != 1:
            raise ValueError("缺少配置开关：" + name)
    path = Path(directory) / "test_robot_config.h"
    path.write_text(text, encoding="utf-8")
    # 强制包含发生在 robot_parameters.c 的宏定义之前，故单独编译原配置的实值区。
    definitions = text.split("#ifdef ROBOT_CONFIG_DEFINE_PARAMETERS", 1)[1].rsplit(
        "#endif", 2
    )[0]
    unit = Path(directory) / "test_parameters.c"
    unit.write_text(definitions, encoding="utf-8")
    return ["-include", str(path), str(unit)]
