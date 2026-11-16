"""汇总实车抓取配置并列出未验收项；纯文件操作，不连接硬件。

默认草稿保留真实验收状态，不能用它启动抓取。显式 --trial-run 可生成
专用V5试抓配置取得证据；不覆盖服务默认读取的 dynamic_pick_calibration.json。
"""
import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vision'))
from dynamic_pick_service import Geometry
from dynamic_grasp import Limits
from indexed_stop_pick import IndexedStopPick, rule_stop_centers
from dot_grasp_mapping import merge_runtime


def read(path):
    return json.loads(path.read_text(encoding='utf8'))


def firmware_number(text, name):
    """仅解析数值常量加法，不执行C文本或任意表达式。"""
    value = re.search(r'const\s+(?:float|int)\s+'+name+r'\s*=\s*([^;]+);', text)
    if not value:
        raise ValueError('缺少固件常量：'+name)
    terms = value[1].split('+')
    if not all(re.fullmatch(r'\s*-?\d+(?:\.\d+)?f?\s*', t) for t in terms):
        raise ValueError('请人工核对常量表达式：'+name)
    return sum(float(t.strip().rstrip('f')) for t in terms)


def raw_parking_geometry(text):
    """只读数值define；导航与视觉从同一车边净距推算盘心，不执行C表达式。"""
    def number(name):
        match = re.search(r'^#define '+name+r'\s+(-?\d+(?:\.\d+)?)f?\s*$', text, re.MULTILINE)
        if match is None:
            raise ValueError('缺少数值几何参数：'+name)
        return float(match[1])
    intrusion = number('RAW_DISK_FIELD_INTRUSION_MM')
    half = number('RAW_BODY_HALF_LENGTH_MM')
    gap = number('RAW_BODY_EDGE_CLEARANCE_MM')
    radius = number('RAW_DISK_RADIUS_MM')
    pivot = number('RAW_ARM_PIVOT_FORWARD_MM')
    reference_intrusion = number('RAW_REFERENCE_DISK_INTRUSION_MM')
    reference_y = number('RAW_REFERENCE_NAV_Y_MM')
    reference_gap = number('RAW_REFERENCE_BODY_EDGE_CLEARANCE_MM')
    if not (0 <= intrusion <= 2*radius and half > 0 and gap > 0 and 0 <= pivot < half):
        raise ValueError('原料区停车几何无效')
    return dict(disk_field_intrusion_mm=intrusion, body_half_length_mm=half,
                body_disk_edge_gap_mm=gap, disk_radius_mm=radius,
                reference_disk_intrusion_mm=reference_intrusion,
                reference_navigation_y_mm=reference_y,
                reference_body_edge_clearance_mm=reference_gap,
                pivot_forward_offset_mm=pivot,
                navigation_y_mm=reference_y+intrusion-reference_intrusion+gap-reference_gap,
                disk_center_forward_mm=half+gap+radius-pivot)


def build(root=ROOT):
    folder = root/'output/two-camera-calibration-20261029'
    firmware = root/'firmware/app/robot_config.h'
    text = firmware.read_text(encoding='utf8')
    c = read(root/'vision/dynamic_pick_calibration.example.json')
    mapping = read(folder/'dot_grasp_mapping.trial.json')
    indexed = read(folder/'indexed_search.rule-trial.json')
    cadence_path=folder/'pick_cadence.json'
    if cadence_path.exists():
        from pick_cadence import PickCadence
        cadence=read(cadence_path)
        PickCadence(cadence)  # 拒绝无效节拍，不静默回默认值。
        indexed['cadence']=cadence
        indexed['move_seconds']=cadence['move_seconds']
        indexed['dwell_seconds']=cadence['dwell_seconds']
    parking = raw_parking_geometry(text)
    indexed['rule_layout']['center_xy_mm'][0] = parking['disk_center_forward_mm']
    indexed['installation_geometry'].update(parking)
    indexed['centers_xy_mm'] = rule_stop_centers(indexed['rule_layout']).tolist()
    indexed['assumptions'] = [a for a in indexed['assumptions'] if '40mm' not in a]
    indexed['assumptions'].append(f"固件几何：盘沿伸入{parking['disk_field_intrusion_mm']:g}mm，车边净距{parking['body_disk_edge_gap_mm']:g}mm，导航y={parking['navigation_y_mm']:g}mm")
    angles = {r['name']: r['yaw_deg'] for r in read(folder/'arm_servo_positions.json')['records']}
    yaw = angles['放置位置']
    c.update(calibration_trial=True, pick_strategy='indexed_stop_v5',
             dot_grid_mapping=mapping, image_size=mapping['image_size'],
             device_binding=mapping['device_binding'],
             base_radius_mm=firmware_number(text, 'RH_REACH_OFFSET_MM'),
             push_scale=firmware_number(text, 'RH_REACH_PER_PUSH'),
             home_grip_z_mm=150.0, yaw_zero_deg=yaw,
             # 旧公式 atan2(右,前)，新公式 atan2(左,前)，符号相反。
             yaw_sign=-firmware_number(text, 'RH_YAW_SIGN'),
             indexed_search=indexed, worker_url=None,
             continuous_follow=True, contour_first=True)
    # 这是软件限位盒，不是碰撞验收；swept_volume_validated保持false。
    c['validated_joint_box'] = [[firmware_number(text,'RH_PUSH_MIN_MM'),
                                 firmware_number(text,'RH_PUSH_MAX_MM')],
                                [0,firmware_number(text,'RAW_DEBUG_LIFT_MAX_MM')], [0,360]]
    # 原料侧两个停位下降38mm，靠车停位在试抓配置中覆盖为45mm。识别平面仍使用实测物块顶面140mm。
    c['materials'] = {str(i): dict(top_z_mm=140., grasp_z_mm=c['home_grip_z_mm']-38., top_radius_mm=15.)
                      for i in range(1,7)}
    c['installation'] = dict(tool_origin='夹爪底端中心',
        neck_length_mm=8, neck_source='tools/ring_grasp_geometry.py PROFILE，待核对实物',
        home_yaw_deg=angles['上电位置'], tray_yaw_deg=angles['物料盘位置'],
        tray_push_mm=55, tray_pick_lift_mm=35, tray_drop_lift_mm=30,
        grip_close_deg=15.3, grip_open_deg=60.2,
        note='料盘/夹爪执行参数由固件持有，此处仅留档，不另发动作')
    c['parameter_status'] = dict(
        timing='未测：不能从帧率推断曝光至读帧、串口和编码器时延',
        workspace='仅软件限位，尚无三个观察位到低位的整段扫掠验收',
        neck='CAD直段8mm；用户确认接触方式，尚需核对当前实物尺寸',
        controller='limits沿用现有调试初值，不是实测最优参数',
        disk=f"规则名义点+车边距盘边{indexed['installation_geometry']['body_disk_edge_gap_mm']:g}mm（按停车点偏移推算），最终抓取用视觉目标")
    c['source_sha256'] = {str(p.relative_to(root)).replace('\\','/'):
                         hashlib.sha256(p.read_bytes()).hexdigest()
                         for p in (firmware, folder/'dot_grasp_mapping.trial.json',
                                   folder/'indexed_search.rule-trial.json',
                                   folder/'arm_servo_positions.json')}
    # 只合并已允许的点阵试验映射，不改时序、扫掠、抓取成功标志。
    c = merge_runtime(c, mapping, calibration_trial=True)
    g = Geometry(c)
    planner = IndexedStopPick(indexed, g, Limits(**c['limits']), calibration_trial=True)
    grasp_z = c['materials']['1']['grasp_z_mm']
    targets = [g.inverse(p,grasp_z,yaw).tolist() for p in planner.centers]
    report = dict(ready_to_run=False,
        blockers=['timing_validated：四项实测时延与闭爪时间缺少记录',
                  'swept_volume_validated：软件限位不代表整段无碰撞'],
        caveats=['当前实物顶部直段应核对是否为CAD的8mm',
                 '点阵相机高度仍存在17.438mm差异，仅限已授权试验'],
        observer_poses=[q.tolist() for q in planner.observers],
        overview_pose=None if planner.overview_pose is None else planner.overview_pose.tolist(),
        grasp_poses=targets, descent_mm=c['home_grip_z_mm']-grasp_z,
        nominal_targets_within_software_limits=all(g.corridor(q,q) for q in targets))
    return c, report


def enable_trial(config, report):
    """用户授权的实车测量模式，估计值不改写为实测验收。"""
    import copy
    c, r = copy.deepcopy(config), copy.deepcopy(report)
    c['trial_policy'] = 'indexed_v5_measure_timing_and_clearance'
    # 起始估计，不由30/120fps反推曝光时刻，不宣称预测精度。
    # 测试采用停稳抓取；用日志/视频复核运动相机与目标配对后再更新。
    estimates = dict(camera_latency_seconds=.030, feedback_latency_seconds=.010,
                     command_latency_seconds=.020, encoder_latency_seconds=.010)
    c.update(estimates)
    c['limits']['close_seconds'] = .300
    # 图像采集至识别完成允许500ms；与MCU回包时限同步，不放宽编码器时效。
    c['limits']['max_frame_age'] = .500
    # 兼容通用Limits的预测预算校验；V5不以此预测移动目标并下抓。
    c['limits']['max_prediction'] = .800
    # 实拍同一物块的顶面反光可令圆心跳数毫米，试抓放宽停稳和重识别门限。
    # 闭爪仍使用原 capture_error，不把这里的门限当作夹取精度。
    c['indexed_search'].update(restart_mm=4.5,
                               direct_grasp=True,center_only=True,circular_search=False,
                               loss_return_overview=False,
                               orbit_direction_search=True)
    # 靠车侧停位0使用45mm，两个侧停位使用物料配置中的38mm。
    c['indexed_search']['descent_by_stop_mm'] = {'0': 45.}
    c['limits']['capture_error'] = 4.
    timeout = float(c['indexed_search'].get('pick_timeout_seconds', 40))
    if not 1 <= timeout <= 300 or not timeout.is_integer():
        raise ValueError('单块超时必须是 1～300 的整数秒')
    enabled = bool(c['indexed_search'].get('timeout_skip_enabled', False))
    c['indexed_search'].update(pick_timeout_seconds=int(timeout), timeout_skip_enabled=enabled)
    c['limits']['timeout_seconds'] = timeout if enabled else 40.
    c['trial_estimates'] = dict(latencies=estimates, close_seconds=.300,
        measured=False, note='调试初值；闭爪0.3秒也不是实测，需观察是否充分到位')
    c['parameter_status']['timing'] = '未测；专用V5试抓使用显式估计，日志保留未验收提示'
    from dynamic_pick_service import DynamicPickService
    DynamicPickService(None,None,c,calibration_trial=True).load()
    r.update(ready_to_run=False, ready_for_authorized_trial=True,
             trial_only=True, pending_measurements=r.pop('blockers'))
    r['trial_descent_mm_by_stop'] = [45., r['descent_mm'], r['descent_mm']]
    return c, r


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path,
                        default=ROOT/'output/two-camera-calibration-20261029')
    parser.add_argument('--trial-run', action='store_true',
                        help='显式生成用户授权的V5试抓配置；不改验收标志、不启动硬件')
    args=parser.parse_args()
    c, report=build()
    if args.trial_run:
        c, report=enable_trial(c,report)
    args.output_dir.mkdir(parents=True,exist_ok=True)
    config_name='dynamic_pick_calibration.trial.json' if args.trial_run else 'dynamic_pick_runtime.draft.json'
    report_name='raw_pick_trial_readiness.json' if args.trial_run else 'raw_pick_readiness.json'
    for name, value in [(config_name,c), (report_name,report)]:
        (args.output_dir/name).write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__ == '__main__':
    main()
