"""纯离线转盘避让边界检查；不连接设备、不输出可执行关节命令。

将任意相位的剩余物块并集建成圆环。只验证中心轨迹的圆包络，不能
代替夹爪支架/相机/料盘CAD扫掠验证。抓取点位于圆环内，必须另验退出段。
"""
import json
import math
from pathlib import Path


def segment_radial_bounds(a, b, center):
    """连续线段到盘心的最小/最大距离，避免离散采样漏掉穿越。"""
    ax, ay = a[0]-center[0], a[1]-center[1]
    dx, dy = b[0]-a[0], b[1]-a[1]
    length2 = dx*dx+dy*dy
    t = max(0., min(1., -(ax*dx+ay*dy)/length2)) if length2 else 0.
    return math.hypot(ax+t*dx, ay+t*dy), max(math.hypot(ax, ay), math.hypot(ax+dx, ay+dy))


def all_phase_segment_clear(a, b, center, orbit, combined_radius):
    """True仅表示指定平面圆包络与任意相位物块不相交；接触也算未通过。"""
    values = (*a, *b, *center, orbit, combined_radius)
    if not all(math.isfinite(v) for v in values) or orbit <= 0 or combined_radius <= 0:
        raise ValueError('几何参数必须有限，半径必须为正')
    low, high = segment_radial_bounds(a, b, center)
    return high < orbit-combined_radius or low > orbit+combined_radius


def build_report(root):
    cfg = json.loads((root/'output/two-camera-calibration-20261029/indexed_search.rule-trial.json').read_text(encoding='utf8'))
    # 与当前固件读取同一几何常量，不修改运行配置。
    from build_raw_pick_runtime import firmware_number
    fw = (root/'firmware/app/robot_config.h').read_text(encoding='utf8')
    base = firmware_number(fw, 'RH_REACH_OFFSET_MM')
    scale = firmware_number(fw, 'RH_REACH_PER_PUSH')
    reach = base+scale*firmware_number(fw, 'RH_PUSH_MAX_MM')
    center = cfg['rule_layout']['center_xy_mm']
    orbit = 100.
    rows = []
    # 25mm仅来自旧CAD物块底半径；完整夹爪包络未知，扫描而非伪造实测值。
    for tool_radius in (25., 35., 45., 55.):
        gap = tool_radius+25.+5.
        available = 0
        for angle in range(360):
            theta = math.radians(angle)
            exit_point = [center[0]+(orbit+gap)*math.cos(theta), center[1]+(orbit+gap)*math.sin(theta)]
            available += math.hypot(*exit_point) <= reach
        rows.append(dict(assumed_tool_radius_mm=tool_radius, obstacle_radius_mm=25,
                         illustrative_margin_mm=5, forbidden_radial_band_mm=[max(0,orbit-gap),orbit+gap],
                         outer_exit_reachable_directions_of_360=available,
                         note='仅径向退出终点的最大伸出检查；不代表退出段或整路可行'))
    return dict(center_xy_mm=center, max_tool_reach_mm=reach, orbit_mm=orbit,
                minimum_far_side_exit_reach_mm=math.hypot(*center)+155,
                assumptions=rows, conclusion='固定通道不能保证任意盘面相位避碰；外侧退出也非全相位可达',
                runtime_changed=False,
                missing=['完整张开/闭合夹爪及携带物块包络','携带物块最高位最低点','车载料盘扫掠包络',
                         '实际盘心偏差与转速/启停上界','实际轴跟随误差与执行时延'])


if __name__ == '__main__':
    print(json.dumps(build_report(Path(__file__).resolve().parents[1]), ensure_ascii=False, indent=2))
