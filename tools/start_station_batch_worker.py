"""启动电脑三圆批处理服务；不连接Jetson，不发送运动指令。"""
import json
import os
import subprocess
import sys
import time
from pathlib import Path
from urllib.request import Request, urlopen
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'vision'))
from station_batch_protocol import profile_digest
from held_station_profile import load_held_station


def main():
    token_path = ROOT/'tmp/station-motion-token.txt'
    profile = ROOT/'output/two-camera-calibration-20261029/held_station_manual_motion.json'
    config = load_held_station(155.2, profile, allow_manual=True)
    expected = profile_digest(config['camera'], config['target'])
    token = token_path.read_text().strip()
    def health():
        request = Request('http://192.168.137.1:18982/health', headers={'Authorization':'Bearer '+token})
        with urlopen(request, timeout=2) as response:
            return json.load(response)
    try:
        state = health()
    except OSError:
        folder = ROOT/'output/station-batch-worker'
        folder.mkdir(exist_ok=True)
        with (folder/'stdout.log').open('ab') as out, (folder/'stderr.log').open('ab') as err:
            process = subprocess.Popen([sys.executable, '-u', str(ROOT/'vision/station_batch_worker.py'),
                '--token-file', str(token_path), '--profile', str(profile),
                '--archive', str(folder/'captures')], stdout=out, stderr=err,
                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        for _ in range(40):
            if process.poll() is not None:
                raise RuntimeError('三圆电脑服务启动失败，请检查 '+str(folder/'stderr.log'))
            try:
                state = health()
                break
            except OSError:
                time.sleep(.25)
        else:
            raise RuntimeError('三圆电脑服务启动超时')
        (folder/'worker.pid').write_text(str(process.pid))
    if state.get('version') != 'held-station-batch-v1' or state.get('calibration_sha256') != expected or state.get('serial_owner') is not False:
        raise RuntimeError('三圆服务版本或标定不匹配；请关闭旧三圆服务后重开，未终止未知进程')
    print('三圆电脑服务就绪：原生MJPEG，五帧并行，18982；图像保存到output/station-batch-worker/captures')


if __name__ == '__main__':
    main()
