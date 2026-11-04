"""把串口日志中的~WHEEL行导出CSV；保留原始CPOS，不当作独立地面距离。"""
import argparse
import csv
from pathlib import Path


def export(source, destination):
    rows = []
    segment = 0
    config = []
    for line in source.read_text(encoding='utf8', errors='replace').splitlines():
        if '~WCFG:BEGIN' in line:
            segment += 1
        if '~WCFG:' in line or '~WEND:' in line:
            config.append(line)
        if '~WHEEL:' not in line:
            continue
        row = {'segment': segment}
        for field in line.split('~WHEEL:', 1)[1].split(':'):
            # 字段名只含大写字母；值保留原文，禁止偷偷改变脉冲单位或比例。
            index = 0
            while index < len(field) and 'A' <= field[index] <= 'Z':
                index += 1
            if index and index < len(field):
                row[field[:index]] = field[index:]
        if all(key in row for key in ('MS', 'W', 'CPOS', 'PLAN', 'REQ', 'SENT')):
            rows.append(row)
    if not rows:
        raise ValueError('日志没有完整WHEEL记录；需启用NAV_WHEEL_TRACE_ENABLED并等待段结束导出')
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with destination.open('w', encoding='utf-8-sig', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    destination.with_suffix('.config.txt').write_text('\n'.join(config), encoding='utf8')
    return len(rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    target = args.output or args.log.with_suffix('.wheels.csv')
    print('%s: %d条轮记录' % (target, export(args.log, target)))
