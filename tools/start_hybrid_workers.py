"""抓取留在 Jetson；只启动电脑扫码和三圆服务。"""
import os
import subprocess
import sys
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def start(log=print):
    for name,args in [('configure_qr_connection.py',['--local-only']),('start_station_batch_worker.py',[])]:
        result=subprocess.run([sys.executable,str(ROOT/'tools'/name)]+args,cwd=ROOT,
            capture_output=True,text=True,encoding='utf8',errors='replace',
            env={**os.environ,'PYTHONUTF8':'1','PYTHONIOENCODING':'utf-8'},
            creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0),timeout=90)
        if result.returncode:raise RuntimeError(result.stdout+result.stderr)
        log(result.stdout.strip())


if __name__=='__main__':start()
