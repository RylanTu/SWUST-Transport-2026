"""启动电脑试抓识别服务（18983），不拥有串口、不发送机构动作。"""
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from urllib.request import Request, urlopen

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'vision'))


POWERSHELL = Path(r'C:/Users/Rylan/.cache/codex-runtimes/codex-primary-runtime/dependencies/native/powershell/pwsh.exe')


def owned_worker(row, pid):
    """PID必须来自本入口记录，脚本、配置路径和端口也必须匹配。"""
    import re
    text=str(row.get('CommandLine','')).replace('\\','/').lower()
    return (row.get('ProcessId')==pid
            and str(ROOT/'vision/station_precision_worker.py').replace('\\','/').lower() in text
            and str(ROOT/'output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json').replace('\\','/').lower() in text
            and re.search(r'--port\s+18983(?:\s|$)',text) is not None
            and '--raw-pick-trial' in text
            and Path(row.get('ExecutablePath','')).name.lower() in ('python.exe','pythonw.exe'))


def stop_owned_worker():
    pid_file=ROOT/'output/raw-pick-worker/worker.pid'
    pid=int(pid_file.read_text().strip())
    script=f'Get-CimInstance Win32_Process -Filter "ProcessId={pid}" | Select-Object ProcessId,ExecutablePath,CommandLine | ConvertTo-Json -Compress'
    result=subprocess.run([str(POWERSHELL),'-NoProfile','-Command',script],
                          capture_output=True,text=True,encoding='utf8',check=True)
    row=json.loads(result.stdout.strip() or '{}')
    if not owned_worker(row,pid):
        raise RuntimeError('18983进程身份无法确认，未终止；请检查worker.pid及进程路径')
    # Windows虚拟环境python可能有代理子进程，必须终止确认过的服务进程树。
    subprocess.run(['taskkill','/PID',str(pid),'/T','/F'],capture_output=True,check=True)


def start():

    from dynamic_pick_service import DynamicPickService
    from dynamic_inference import calibration_digest
    from release_identity import source_digest
    expected_source = source_digest(ROOT/'vision')
    config=ROOT/'output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json'
    token_file=ROOT/'tmp/station-motion-token.txt'
    token=token_file.read_text().strip()
    svc=DynamicPickService(None,None,json.loads(config.read_text(encoding='utf8')),calibration_trial=True)
    svc.load(); expected=calibration_digest(svc.settings)
    def health():
        with urlopen(Request('http://192.168.137.1:18983/health',
                     headers={'Authorization':'Bearer '+token}),timeout=2) as response:
            return json.load(response)
    try: state=health()
    except OSError: state=None
    if state is not None and (state.get('dynamic_calibration_sha256')!=expected
                              or state.get('source_sha256')!=expected_source):
        if state.get('serial_owner') is not False or 'dynamic-v2' not in state.get('capabilities',[]):
            raise RuntimeError('18983不是无串口抓取服务，未终止')
        stop_owned_worker()
        for _ in range(40):
            try: health()
            except OSError: break
            time.sleep(.1)
        else: raise RuntimeError('旧抓取服务仍占用18983，未启动重复进程')
        state=None
    if state is None:
        folder=ROOT/'output/raw-pick-worker';folder.mkdir(parents=True,exist_ok=True)
        with (folder/'stdout.log').open('ab') as out,(folder/'stderr.log').open('ab') as err:
            proc=subprocess.Popen([sys.executable,'-u',str(ROOT/'vision/station_precision_worker.py'),
                '--port','18983','--token-file',str(token_file),
                '--dynamic-calibration',str(config),'--raw-pick-trial'],
                cwd=ROOT,stdout=out,stderr=err,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        (folder/'worker.pid').write_text(str(proc.pid))
        for _ in range(40):
            if proc.poll() is not None: raise RuntimeError('抓取电脑服务退出，请检查output/raw-pick-worker/stderr.log')
            try: state=health();break
            except OSError: time.sleep(.25)
        else: raise RuntimeError('抓取电脑服务启动超时')
        (folder/'worker.pid').write_text(str(proc.pid))
    if (state.get('dynamic_calibration_sha256')!=expected or state.get('source_sha256')!=expected_source or state.get('serial_owner') is not False
            or 'dynamic-v2' not in state.get('capabilities',[])):
        raise RuntimeError('18983存在配置不一致的服务，未终止未知进程')
    print('PC raw-pick worker ready: 18983; calibration '+expected)
    return expected


if __name__=='__main__':start()
