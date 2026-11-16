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
from release_identity import source_digest


def owned_worker(row, pid):
    text=str(row.get('CommandLine','')).replace('\\','/').lower()
    return (row.get('ProcessId')==pid
            and str(ROOT/'vision/station_batch_worker.py').replace('\\','/').lower() in text
            and str(ROOT/'output/two-camera-calibration-20261029/held_station_manual_motion.json').replace('\\','/').lower() in text
            and str(ROOT/'tmp/station-motion-token.txt').replace('\\','/').lower() in text
            and Path(row.get('ExecutablePath','')).name.lower() in ('python.exe','pythonw.exe'))


def stop_owned_worker():
    from start_raw_pick_worker import POWERSHELL
    pid=int((ROOT/'output/station-batch-worker/worker.pid').read_text().strip())
    script=f'Get-CimInstance Win32_Process -Filter "ProcessId={pid}" | Select-Object ProcessId,ExecutablePath,CommandLine | ConvertTo-Json -Compress'
    result=subprocess.run([str(POWERSHELL),'-NoProfile','-Command',script],capture_output=True,text=True,encoding='utf8',check=True)
    if not owned_worker(json.loads(result.stdout.strip() or '{}'),pid):
        raise RuntimeError('三圆进程身份无法确认，未终止；请检查worker.pid及进程路径')
    subprocess.run(['taskkill','/PID',str(pid),'/T','/F'],capture_output=True,check=True)


def main():
    token_path = ROOT/'tmp/station-motion-token.txt'
    profile = ROOT/'output/two-camera-calibration-20261029/held_station_manual_motion.json'
    config = load_held_station(155.2, profile, allow_manual=True)
    expected = profile_digest(config['camera'], config['target'])
    expected_source = source_digest(ROOT/'vision')
    token = token_path.read_text().strip()
    def health():
        request = Request('http://192.168.31.249:18982/health', headers={'Authorization':'Bearer '+token})
        with urlopen(request, timeout=2) as response:
            return json.load(response)
    try:
        state = health()
    except OSError:
        state = None
    if state is not None and (state.get('calibration_sha256') != expected
                              or state.get('source_sha256') != expected_source):
        if state.get('version') != 'held-station-batch-v1' or state.get('serial_owner') is not False:
            raise RuntimeError('18982不是无串口三圆服务，未终止')
        stop_owned_worker()
        for _ in range(40):
            try: health()
            except OSError: break
            time.sleep(.1)
        else: raise RuntimeError('旧三圆服务仍占用18982，未启动重复进程')
        state = None
    if state is None:
        folder = ROOT/'output/station-batch-worker'
        folder.mkdir(exist_ok=True)
        with (folder/'stdout.log').open('ab') as out, (folder/'stderr.log').open('ab') as err:
            process = subprocess.Popen([sys.executable, '-u', str(ROOT/'vision/station_batch_worker.py'),
                '--host', '192.168.31.249', '--token-file', str(token_path), '--profile', str(profile),
                '--archive', str(folder/'captures')], stdout=out, stderr=err, env={**os.environ, 'SWUST_AUTO_SAVE_IMAGES':'0'},
                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        (folder/'worker.pid').write_text(str(process.pid))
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
    if state.get('version') != 'held-station-batch-v1' or state.get('calibration_sha256') != expected or state.get('source_sha256') != expected_source or state.get('serial_owner') is not False:
        raise RuntimeError('三圆服务版本或标定不匹配；请关闭旧三圆服务后重开，未终止未知进程')
    print('三圆电脑服务就绪：原生MJPEG，五帧并行，18982；自动存图已关闭')


if __name__ == '__main__':
    main()
