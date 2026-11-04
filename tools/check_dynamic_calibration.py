"""供一键启动脚本使用；只验收并输出摘要，不打开设备。"""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'vision'))
from dynamic_pick_service import DynamicPickService
from dynamic_inference import calibration_digest


def check(path):
    service = DynamicPickService(None, None, json.loads(Path(path).read_text(encoding='utf8')))
    service.load()
    return calibration_digest(service.settings)


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('path',type=Path)
    print(check(parser.parse_args().path))
