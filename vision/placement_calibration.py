"""放置标定面板的实测机械姿态保存。"""

import copy
import json
import math
from pathlib import Path
from height_grasp import PUSH_MAX_MM

GROUPS = ("rough_flat", "rough_pickup", "temp_flat", "temp_stack")
BLOCK_STACK_HEIGHT_MM = 60  # 实测物块高度；升降软件坐标向下增大。
# 与固件的地面槽位一致，角度已换算到当前舵机基准，前推已扣除25mm。
_CURRENT = {
    "rough_flat": ((86.5, 128, 331.3), (21.2, 128, 283.5), (89.0, 128, 237.3)),
    "rough_pickup": ((86.5, 128, 331.0), (21.5, 128, 283.5), (89.0, 128, 237.5)),
    "temp_flat": ((86.0, 128, 331.3), (21.5, 128, 283.5), (89.0, 128, 237.5)),
    "temp_stack": ((86.0, 68, 331.3), (21.5, 68, 283.5), (89.0, 68, 237.5)),
}


def defaults():
    result = {
        "version": 1,
        "tray": {
            "push_mm": 55.0,
            "yaw_actual_deg": 155.2,
            "pickup_lift_mm": 35,
            "dropoff_lift_mm": 30,
            "confirmed": True,
        },
    }
    for group in GROUPS:
        result[group] = [
            dict(
                push_mm=float(push),
                lift_mm=int(lift),
                yaw_actual_deg=float(command),
                confirmed=True,
            )
            for push, lift, command in _CURRENT[group]
        ]
    return result


def pose(push_mm, lift_mm, yaw_actual_deg, confirmed):
    values = (push_mm, lift_mm, yaw_actual_deg)
    if any(
        isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x)
        for x in values
    ):
        raise ValueError("放置位置必须是有限数字")
    if (
        not 1 <= push_mm <= PUSH_MAX_MM
        or isinstance(lift_mm, bool)
        or not isinstance(lift_mm, int)
        or not 0 <= lift_mm <= 135
    ):
        raise ValueError("推出须为1～190mm，升降须为0～135mm整数")
    if not 0 <= yaw_actual_deg <= 360:
        raise ValueError("机械臂实际角度须为0～360°")
    if not isinstance(confirmed, bool):
        raise ValueError("请勾选确认此组实际放置位已经试放")
    return dict(
        push_mm=round(float(push_mm), 1),
        lift_mm=lift_mm,
        yaw_actual_deg=round(float(yaw_actual_deg), 1),
        confirmed=confirmed,
    )


def validate(data):
    if not isinstance(data, dict) or data.get("version") != 1:
        raise ValueError("放置标定文件版本无效")
    tray = data.get("tray")
    if not isinstance(tray, dict):
        raise ValueError("转盘取放位缺失")
    checked_tray = pose(
        tray.get("push_mm"),
        tray.get("pickup_lift_mm"),
        tray.get("yaw_actual_deg"),
        tray.get("confirmed"),
    )
    dropoff = tray.get("dropoff_lift_mm")
    if (
        isinstance(dropoff, bool)
        or not isinstance(dropoff, int)
        or not 0 <= dropoff <= 135
    ):
        raise ValueError("转盘放置升降须为0～135mm整数")
    checked_tray.update(
        pickup_lift_mm=checked_tray.pop("lift_mm"), dropoff_lift_mm=dropoff
    )
    result = {"version": 1, "tray": checked_tray}
    for group in GROUPS:
        rows = data.get(group)
        if not isinstance(rows, list) or len(rows) != 3:
            raise ValueError(group + " 必须有1～3号三个位置")
        result[group] = [
            pose(
                row.get("push_mm"),
                row.get("lift_mm"),
                row.get("yaw_actual_deg"),
                row.get("confirmed"),
            )
            for row in rows
        ]
    return result


class PlacementCalibration:
    def __init__(self, path):
        self.path = Path(path)
        self.data = defaults()
        if self.path.exists():
            self.data = validate(json.loads(self.path.read_text(encoding="utf-8")))

    def snapshot(self):
        return copy.deepcopy(self.data)

    def save_pose(self, group, slot, values):
        if group == "tray":
            checked = pose(
                values.get("push_mm"),
                values.get("pickup_lift_mm"),
                values.get("yaw_actual_deg"),
                values.get("confirmed"),
            )
            dropoff = values.get("dropoff_lift_mm")
            if (
                isinstance(dropoff, bool)
                or not isinstance(dropoff, int)
                or not 0 <= dropoff <= 135
            ):
                raise ValueError("转盘放置升降须为0～135mm整数")
            checked["pickup_lift_mm"] = checked.pop("lift_mm")
            checked["dropoff_lift_mm"] = dropoff
            self.data["tray"] = checked
        else:
            if group not in GROUPS or isinstance(slot, bool) or slot not in (1, 2, 3):
                raise ValueError("放置工位或槽位无效")
            checked = pose(
                values.get("push_mm"),
                values.get("lift_mm"),
                values.get("yaw_actual_deg"),
                values.get("confirmed"),
            )
            self.data[group][slot - 1] = checked
        self.save()
        return self.snapshot()

    def save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix(".tmp")
        temporary.write_text(
            json.dumps(self.data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        temporary.replace(self.path)


def header(data):
    """导出C定义，替换robot_config.h的放置姿态标记段。"""
    data = validate(data)
    tray = data["tray"]
    rows = [
        "/* BEGIN_PLACEMENT_POSES */",
        "const int TRAY_PICKUP_LIFT_MM = %d;" % tray["pickup_lift_mm"],
        "const int TRAY_DROPOFF_LIFT_MM = %d;" % tray["dropoff_lift_mm"],
        "const int PLACEMENT_BLOCK_STACK_HEIGHT_MM = 60;",
        "const unsigned char station_slot_order[3] = {1, 2, 3};",
        "const PlacementPose placement_tray = {%.1ff, %d, %.1ff, %d};"
        % (
            tray["push_mm"],
            tray["pickup_lift_mm"],
            tray["yaw_actual_deg"],
            int(tray["confirmed"]),
        ),
    ]
    for group in GROUPS:
        rows.append("const PlacementPose placement_%s[3] = {" % group)
        rows.extend(
            "    {%.1ff, %d, %.1ff, %d}%s"
            % (
                row["push_mm"],
                row["lift_mm"],
                row["yaw_actual_deg"],
                int(row["confirmed"]),
                "," if i < 2 else "",
            )
            for i, row in enumerate(data[group])
        )
        rows.append("};")
    rows.append("/* END_PLACEMENT_POSES */")
    return "\n".join(rows) + "\n"
