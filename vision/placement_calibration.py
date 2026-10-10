"""Saved physical arm poses for the placement calibration panel."""
import copy
import json
import math
from pathlib import Path
from height_grasp import PUSH_MAX_MM

GROUPS = ('rough_flat', 'rough_pickup', 'temp_flat', 'temp_stack')
BLOCK_STACK_HEIGHT_MM = 60  # Measured block height; lift coordinates increase downward.
# Ground slot numbers, independent of the three tray pockets.
SLOT_NUMBERING = 'ground-1-at-229'
_CURRENT = {
    'rough_flat': ((113.5, 125, 229.0), (47, 125, 182.0), (111.5, 125, 134.0)),
    'rough_pickup': ((113.5, 125, 229.0), (47, 125, 182.0), (111.5, 125, 134.0)),
    'temp_flat': ((113.5, 125, 229.0), (47, 125, 182.0), (111.5, 125, 134.0)),
    'temp_stack': ((113.5, 65, 229.0), (47, 65, 182.0), (111.5, 65, 134.0)),
}


def defaults():
    result = {'version': 1, 'slot_numbering': SLOT_NUMBERING, 'tray': {
        'push_mm': 1.0, 'yaw_actual_deg': 52.9,
        'pickup_lift_mm': 33, 'dropoff_lift_mm': 25, 'confirmed': True}}
    for group in GROUPS:
        result[group] = [dict(push_mm=float(push), lift_mm=int(lift),
                              yaw_actual_deg=float(command),
                              confirmed=True)
                         for push, lift, command in _CURRENT[group]]
    return result


def pose(push_mm, lift_mm, yaw_actual_deg, confirmed):
    values = (push_mm, lift_mm, yaw_actual_deg)
    if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x)
           for x in values):
        raise ValueError('放置位置必须是有限数字')
    if (not 1 <= push_mm <= PUSH_MAX_MM or isinstance(lift_mm, bool)
            or not isinstance(lift_mm, int) or not 0 <= lift_mm <= 135):
        raise ValueError('推出须为1～190mm，升降须为0～135mm整数')
    if not 0 <= yaw_actual_deg <= 360:
        raise ValueError('机械臂实际角度须为0～360°')
    if not isinstance(confirmed, bool):
        raise ValueError('请勾选确认此组实际放置位已经试放')
    return dict(push_mm=round(float(push_mm), 1), lift_mm=lift_mm,
                yaw_actual_deg=round(float(yaw_actual_deg), 1), confirmed=confirmed)


def validate(data):
    if not isinstance(data, dict) or data.get('version') != 1:
        raise ValueError('放置标定文件版本无效')
    tray = data.get('tray')
    if not isinstance(tray, dict):
        raise ValueError('转盘取放位缺失')
    checked_tray = pose(tray.get('push_mm'), tray.get('pickup_lift_mm'),
                        tray.get('yaw_actual_deg'), tray.get('confirmed'))
    dropoff = tray.get('dropoff_lift_mm')
    if isinstance(dropoff, bool) or not isinstance(dropoff, int) or not 0 <= dropoff <= 135:
        raise ValueError('转盘放置升降须为0～135mm整数')
    checked_tray.update(pickup_lift_mm=checked_tray.pop('lift_mm'),
                         dropoff_lift_mm=dropoff)
    numbering = data.get('slot_numbering')
    if numbering not in (None, SLOT_NUMBERING):
        raise ValueError('放置槽位编号版本无效')
    result = {'version': 1, 'slot_numbering': SLOT_NUMBERING, 'tray': checked_tray}
    for group in GROUPS:
        rows = data.get(group)
        if not isinstance(rows, list) or len(rows) != 3:
            raise ValueError(group + ' 必须有1～3号三个位置')
        result[group] = [pose(row.get('push_mm'), row.get('lift_mm'),
                              row.get('yaw_actual_deg'), row.get('confirmed'))
                         for row in rows]
        if numbering is None:
            result[group][0], result[group][2] = result[group][2], result[group][0]
    return result


class PlacementCalibration:
    def __init__(self, path):
        self.path = Path(path)
        self.data = defaults()
        if self.path.exists():
            original = self.path.read_text(encoding='utf-8')
            loaded = json.loads(original)
            self.data = validate(loaded)
            if 'slot_numbering' not in loaded:
                backup = self.path.with_suffix('.before-slot-swap.json')
                if not backup.exists():
                    backup.write_text(original, encoding='utf-8')
                self.save()  # Mark the migration so later loads never swap again.

    def snapshot(self):
        return copy.deepcopy(self.data)

    def save_pose(self, group, slot, values):
        if group == 'tray':
            checked = pose(values.get('push_mm'), values.get('pickup_lift_mm'),
                           values.get('yaw_actual_deg'), values.get('confirmed'))
            dropoff = values.get('dropoff_lift_mm')
            if isinstance(dropoff, bool) or not isinstance(dropoff, int) or not 0 <= dropoff <= 135:
                raise ValueError('转盘放置升降须为0～135mm整数')
            checked['pickup_lift_mm'] = checked.pop('lift_mm')
            checked['dropoff_lift_mm'] = dropoff
            self.data['tray'] = checked
        else:
            if group not in GROUPS or isinstance(slot, bool) or slot not in (1, 2, 3):
                raise ValueError('放置工位或槽位无效')
            checked = pose(values.get('push_mm'), values.get('lift_mm'),
                           values.get('yaw_actual_deg'), values.get('confirmed'))
            self.data[group][slot-1] = checked
        self.save()
        return self.snapshot()

    def save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix('.tmp')
        temporary.write_text(json.dumps(self.data, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        temporary.replace(self.path)


def header(data):
    data = validate(data)

    def cpose(row):
        return '{%.1ff, %d, %.1ff, %d}' % (
            row['push_mm'], row.get('lift_mm', row.get('pickup_lift_mm')),
            row['yaw_actual_deg'], int(row['confirmed']))

    tray = data['tray']
    rows = []
    for group, name in (('rough_flat','placement_rough_flat'),
                        ('rough_pickup','placement_rough_pickup'),
                        ('temp_flat','placement_temp_flat'),
                        ('temp_stack','placement_temp_stack')):
        rows.append('static const PlacementPose %s[3] = {\n    %s\n};' % (
            name, ', '.join(cpose(row) for row in data[group])))
    return '''#ifndef PLACEMENT_CONFIG_H
#define PLACEMENT_CONFIG_H

/* Generated by the placement calibration page. Yaw is the actual servo output angle. */
typedef struct { float push_mm; int lift_mm; float yaw_command_deg; unsigned char confirmed; } PlacementPose;
#define ARM_RETRACT_PUSH_MM 10.0f
#define STATION_DETECT_PUSH_MM 1.0f
#define ARM_PUSH_SPEED_RPM 1600
#define ARM_FINAL_RETRACT_SPEED_RPM 1200
#define ARM_LIFT_SPEED_RPM 3000
#define ARM_PARALLEL_PUSH_MIN_MM 20.0f
#define ARM_PARALLEL_LIFT_MIN_MM 30
#define ARM_PARALLEL_PUSH_WAYPOINT_MM 21.0f
#define ARM_PARALLEL_LIFT_WAYPOINT_MM 31
#define ARM_YAW_START_LIFT_MM 24
#define TRAY_INDEX_ARM_CLEAR_YAW_DEG 120.0f
#define ROUGH_CENTER_GRIP_SETTLE_MS 120U
#define ROUGH_TRANSFER_BLOCK_HEIGHT_MM 60
#define ROUGH_TRANSFER_CLEARANCE_MM 20
#define TRAY_PICKUP_CLEARANCE_MM 8
#define TRAY_PICKUP_TURN_LIFT_MM (TRAY_PICKUP_LIFT_MM > TRAY_PICKUP_CLEARANCE_MM ? TRAY_PICKUP_LIFT_MM - TRAY_PICKUP_CLEARANCE_MM : 0)
#define PLACEMENT_TRAY_CONFIRMED %d
#define TRAY_PICKUP_LIFT_MM %d
#define TRAY_DROPOFF_LIFT_MM %d
static const PlacementPose placement_tray = {%0.1ff, TRAY_PICKUP_LIFT_MM, %0.1ff, PLACEMENT_TRAY_CONFIRMED};
%s
#endif
''' % (int(tray['confirmed']), tray['pickup_lift_mm'], tray['dropoff_lift_mm'],
       tray['push_mm'], tray['yaw_actual_deg'], '\n'.join(rows))
