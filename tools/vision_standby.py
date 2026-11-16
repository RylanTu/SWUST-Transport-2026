"""电脑登录后常驻：维护视觉服务并收集 Jetson 日志，不部署或发送运动指令。"""
import ctypes
import json
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import shlex
import threading
import time
from urllib.request import Request, urlopen

ROOT=Path(__file__).resolve().parents[1]
FOLDER=ROOT/'output/vision-standby'


def logger(name):
    log=logging.getLogger(name);log.setLevel(logging.INFO)
    handler=RotatingFileHandler(str(FOLDER/(name+'.log')),maxBytes=2*1024*1024,backupCount=3,encoding='utf8')
    handler.setFormatter(logging.Formatter('%(asctime)s %(message)s'))
    log.addHandler(handler)
    return log


def workers(log):
    from start_hybrid_workers import start
    from motion_vision_ui import PC_HOST
    previous=None
    while True:
        try:
            token=(ROOT/'tmp/station-motion-token.txt').read_text().strip()
            healthy=True
            for port in (18978,18982):
                try:
                    with urlopen(Request('http://%s:%s/health'%(PC_HOST,port),
                        headers={'Authorization':'Bearer '+token}),timeout=2) as response:
                        state=json.load(response)
                    if state.get('serial_owner') is not False:healthy=False
                except OSError:healthy=False
            if not healthy:start(lambda value:log.info('%s',value))
            state='电脑视觉就绪，等待 Jetson 请求'
        except Exception as exc:
            state='电脑视觉等待热点/服务恢复：'+type(exc).__name__
        if state!=previous:log.info('%s',state);previous=state
        time.sleep(10)


def collect(log,events):
    from motion_vision_ui import connect,command
    cursor_file=FOLDER/'journal-cursor.txt'
    cursor=cursor_file.read_text().strip() if cursor_file.exists() else ''
    connected=False
    while True:
        client=None
        try:
            client,password=connect()
            if not connected:events.info('Jetson 已连接，开始接收日志');connected=True
            while True:
                query='journalctl -u swust-raw-pick-trial --no-pager -o json '
                query+=('--after-cursor='+shlex.quote(cursor)) if cursor else '-n 30'
                try:raw=command(client,password,query)
                except RuntimeError:
                    if not cursor:raise
                    cursor='';continue
                for line in raw.splitlines():
                    row=json.loads(line)
                    log.info('%s',row.get('MESSAGE',''))
                    cursor=row['__CURSOR']
                if raw.strip():
                    pending=cursor_file.with_suffix('.pending');pending.write_text(cursor);pending.replace(cursor_file)
                time.sleep(3)
        except Exception as exc:
            if connected:events.info('Jetson 连接中断，自动重连：%s',type(exc).__name__)
            connected=False
        finally:
            if client is not None:client.close()
        time.sleep(5)


def main():
    mutex=ctypes.windll.kernel32.CreateMutexW(None,False,'Local\\SWUSTVisionStandby') if os.name=='nt' else None
    if mutex and ctypes.windll.kernel32.GetLastError()==183:return
    FOLDER.mkdir(parents=True,exist_ok=True)
    events=logger('standby');log=logger('jetson')
    events.info('常驻服务启动；自动存图保持关闭，只收集文本日志')
    threading.Thread(target=workers,args=(events,),daemon=True).start()
    collect(log,events)


if __name__=='__main__':main()
