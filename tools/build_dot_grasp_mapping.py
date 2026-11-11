"""离线生成点阵运行映射草稿；不会连接设备、启动服务或发送动作。"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vision'))
from dot_grasp_mapping import build


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mapping', type=Path, required=True)
    parser.add_argument('--lenses', type=Path, required=True)
    parser.add_argument('--paper-z', type=float, required=True)
    parser.add_argument('--home-grip-z', type=float, required=True)
    parser.add_argument('--camera-above-grip', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--trial-height-override', action='store_true',
                        help='用户明确许可的实车试验；保留高度不一致和正式未验收状态')
    args = parser.parse_args()
    store = json.loads(args.mapping.read_text(encoding='utf8'))
    profile = json.loads(args.lenses.read_text(encoding='utf8'))['profiles']['gripper']
    report = build(store, profile, paper_z_mm=args.paper_z,
                   home_grip_z_mm=args.home_grip_z,
                   camera_above_grip_mm=args.camera_above_grip,
                   board_to_tool=[[0, 1], [-1, 0]])
    report['trial_height_override'] = args.trial_height_override
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
    print(json.dumps({key: report[key] for key in
                     ('fit_passed', 'max_error_mm', 'camera_height_difference_mm',
                      'height_consistent', 'runtime_accepted', 'skipped_groups')}, ensure_ascii=False))


if __name__ == '__main__':
    main()
