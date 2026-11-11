"""逐色采集夹爪相机原图，比较曝光对颜色分类和像素圆心的影响。"""

import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import re
import shlex

import cv2
import numpy as np

from motion_vision_ui import connect, command
from material_circle_fast import target_circles
from recognition import color_mask, material_top_circles


ROOT = Path(__file__).resolve().parents[1]
SERVICE = 'swust-raw-pick-trial'
COLORS = {'1': '红', '2': '黄', '3': '深蓝', '4': '绿', '5': '黑', '6': '浅蓝'}
DEFAULT_EXPOSURES = tuple(range(500, 3001, 100))

# 在 Jetson 上复用正式相机入口和带回读的 UVC 曝光设置。脚本不打开串口。
CAPTURE = """
import sys
import cv2
from camera_bindings import GRIPPER_CAMERA
from qr_capture import configure_positioning_controls
from recognition import open_camera

folder, count, *exposures = sys.argv[1:]
camera = open_camera(GRIPPER_CAMERA, cv2.CAP_V4L2, group='material')
try:
    assert camera.isOpened(), '夹爪相机打开失败'
    for exposure in map(int, exposures):
        configure_positioning_controls(GRIPPER_CAMERA, exposure_us=exposure)
        # 自动曝光需要更多新帧收敛。每隔 4 帧保存一次，避免只测一瞬间。
        warmup = 45 if exposure == 0 else 30
        for n in range(warmup + 4 * int(count)):
            ok, frame = camera.read()
            if not ok or frame.shape[:2] != (960, 1280):
                raise RuntimeError('夹爪相机未返回 1280×960 原图')
            if n >= warmup and (n - warmup) % 4 == 0:
                name = '%s/%04d-%02d.jpg' % (folder, exposure, (n-warmup)//4)
                if not cv2.imwrite(name, frame, [cv2.IMWRITE_JPEG_QUALITY, 97]):
                    raise RuntimeError('保存原图失败: ' + name)
finally:
    camera.release()
"""


def capture_color(client, password, destination, exposures, count):
    def run(shell, admin=False):
        return command(client, password, shell, admin)

    release = run(f'systemctl show {SERVICE} -p WorkingDirectory --value').strip()
    if not re.fullmatch(r'/home/rylantu/vision/raw-pick-trial-[a-zA-Z0-9-]+', release):
        raise RuntimeError('未找到正在使用的试抓发布目录')
    was_active = run(f'systemctl is-active {SERVICE} || true').strip() == 'active'
    if was_active:
        latest = run(
            f"journalctl -u {SERVICE} -b --no-pager -n 1500 | "
            "grep -E '#D,[0-9]+,1,[1-6],|~DYNEND:' | tail -1"
        ).strip()
        if latest and '~DYNEND:' not in latest:
            raise RuntimeError('日志显示抓取尚未结束，采集暂停')

    remote = run('mktemp -d /tmp/swust-exposure-XXXXXX').strip()
    try:
        if was_active:
            run(f'systemctl stop {SERVICE}', True)
        # 分批采集以适配 SSH 命令超时，全部拍完再恢复视觉服务。
        for start in range(0, len(exposures), 7):
            batch = exposures[start:start+7]
            print(f'采集 {batch[0]}～{batch[-1]} µs', flush=True)
            capture_args = ' '.join(map(shlex.quote, [remote, str(count), *map(str, batch)]))
            run(f'cd {shlex.quote(release)} && PYTHONDONTWRITEBYTECODE=1 timeout 35 '
                f'/usr/bin/python3 -c {shlex.quote(CAPTURE)} {capture_args}')
    finally:
        if was_active:
            run(f'systemctl start {SERVICE} && systemctl is-active {SERVICE}', True)
    destination.mkdir(parents=True)
    with client.open_sftp() as ftp:
        for exposure in exposures:
            for index in range(count):
                name = f'{exposure:04d}-{index:02d}.jpg'
                ftp.get(f'{remote}/{name}', str(destination / name))


def score_exposure(folder, expected_color, exposure, radius):
    """静态同姿态比较，目标顶面须完整进入画面中央。"""
    centers = []
    mixed = 0
    frames = sorted(folder.glob(f'{exposure:04d}-*.jpg'))
    scale = 36. / radius
    for path in frames:
        image = cv2.imread(str(path))
        if image is None:
            raise RuntimeError(f'无法读取原图 {path}')
        height, width = image.shape[:2]
        scaled = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        center_rows = []
        for color in COLORS:
            for row in target_circles(scaled, color, material_top_circles, color_mask, 36):
                u, v = (row['u']+.5)/scale-.5, (row['v']+.5)/scale-.5
                if abs(u-width/2) <= width*.20 and abs(v-height/2) <= height*.20:
                    center_rows.append((color, u, v))
        if any(color != expected_color for color, *_ in center_rows):
            mixed += 1
        if len(center_rows) == 1 and center_rows[0][0] == expected_color:
            centers.append(center_rows[0][1:])
    jitter = None
    if len(centers) > 1:
        xy = np.asarray(centers)
        jitter = round(float(np.max(np.linalg.norm(xy-np.median(xy, axis=0), axis=1))), 2)
    return dict(color=expected_color, exposure_us=exposure, frames=len(frames),
                unique_hits=len(centers), wrong_color_frames=mixed, center_jitter_px=jitter)


def recommend(rows, max_jitter_px):
    usable = [r for r in rows if r['frames'] >= 3 and r['unique_hits'] == r['frames']
              and r['wrong_color_frames'] == 0 and r['center_jitter_px'] <= max_jitter_px]
    fixed = [r for r in usable if r['exposure_us'] > 0]
    return min(fixed, key=lambda r: r['exposure_us']) if fixed else next(iter(usable), None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--colors', nargs='+', choices=COLORS, default=list(COLORS),
                        help='默认按 1～6 采集红、黄、深蓝、绿、黑、浅蓝')
    parser.add_argument('--exposures', nargs='+', type=int, default=DEFAULT_EXPOSURES,
                        help='默认 500～3000 µs、每 100 µs 一档。指定 0 可额外测试自动曝光')
    parser.add_argument('--frames', type=int, default=5)
    parser.add_argument('--radius-px', type=float, default=130., help='原图中的顶面半径，默认 130 px')
    parser.add_argument('--max-jitter-px', type=float, default=3.)
    args = parser.parse_args()
    if (any(v < 0 or v % 100 for v in args.exposures) or not 3 <= args.frames <= 10
            or not 36 <= args.radius_px <= 240 or not 0 < args.max_jitter_px <= 20):
        parser.error('曝光需为非负的 100 µs 整数倍，帧数 3～10，半径 36～240 px，抖动阈值 0～20 px')
    exposures = sorted(set(args.exposures))
    output = ROOT / 'output' / ('gripper-exposure-' + datetime.now().strftime('%Y%m%d-%H%M%S'))
    output.mkdir(parents=True)
    print(f'采集结果将保存到 {output}', flush=True)
    rows, best = [], {}
    for color in dict.fromkeys(args.colors):
        print(f'把{COLORS[color]}物块完整顶面放在画面中央，保持转盘和机械臂静止，其他颜色移出中央。')
        if input('就位按回车，输入 q 结束：').strip().lower() == 'q':
            break
        client, password = connect()
        try:
            capture_color(client, password, output / color, exposures, args.frames)
        finally:
            client.close()
        results = [score_exposure(output / color, color, e, args.radius_px) for e in exposures]
        rows.extend(results)
        best[color] = recommend(results, args.max_jitter_px)
        for row in results:
            label = f"{row['exposure_us']} µs" if row['exposure_us'] else '自动'
            print(f"{label:>9}  检出 {row['unique_hits']}/{row['frames']}  "
                  f"串色 {row['wrong_color_frames']}  圆心偏移 {row['center_jitter_px']} px")
        selection = best[color]
        print('静态推荐：' + (f"{selection['exposure_us']} µs" if selection and selection['exposure_us']
                               else '自动曝光' if selection else '本轮没有曝光通过'))
        with (output / 'results.csv').open('w', newline='', encoding='utf-8-sig') as file:
            writer = csv.DictWriter(file, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        (output / 'recommended.json').write_text(json.dumps(best, ensure_ascii=False, indent=2), encoding='utf8')


if __name__ == '__main__':
    main()
