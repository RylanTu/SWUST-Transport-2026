"""One command: SSH, camera wiring/occupancy, serial, vision, Wi-Fi, optional preview.

Never stops a service or sends motion commands. Reports are saved even when offline.
"""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shlex
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'vision'))
from camera_bindings import GRIPPER_CAMERA, QR_CAMERA, STATION_CAMERA
from motion_vision_ui import connect, command, HOST

ROLES = {'夹爪（总览/跟踪）': GRIPPER_CAMERA, '扫码': QR_CAMERA, '三圆': STATION_CAMERA}


def summarize(report):
    lines = ['Jetson快速检查', '地址：'+report['host'], '耗时：%.1f 秒' % report['elapsed_seconds']]
    if not report['connected']:
        return '\n'.join(lines+['连接失败：'+report.get('error','未知错误')])
    if report.get('error'): lines.append('检查未完成：'+report['error'])
    lines.append('视觉服务：\n'+report.get('service',{}).get('text','未取得'))
    lines.append('串口：'+('、'.join(report.get('serial_devices',[])) or '未发现'))
    for dev, value in report.get('wifi',{}).items():
        lines.append('无线 '+dev+'：'+(value.get('text') or value.get('error','未知')))
    rows = report.get('cameras',[])
    for role, path in ROLES.items():
        lines.append(role+' 绑定路径：'+path+(' [存在]' if any(r['path']==path for r in rows) else ' [缺失]'))
    for index, row in enumerate(rows,1):
        assigned = next((role for role,path in ROLES.items() if row['path']==path),'未绑定')
        lines.append('\n相机%d：程序分配=%s；占用=%s\n%s → %s' %
                     (index,assigned,{True:'是',False:'否',None:'未知'}[row.get('busy')],row['path'],row['device']))
        if row.get('image'):lines.append('预览：'+row['image'])
        if row.get('preview_error'):lines.append('预览未取得：'+row['preview_error'])
    lines.append('\n用途是按接口分配，实际身份请根据画面确认；没有改变绑定或启停正式视觉。')
    return '\n'.join(lines)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview',action='store_true',help='并行采集空闲相机快照；占用相机不打开')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args(argv)
    folder=args.output or ROOT/'output/camera-checks'/datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    folder.mkdir(parents=True,exist_ok=True)
    started=time.monotonic();client=None
    report=dict(host=HOST,connected=False,cameras=[])
    remote='/tmp/swust-camera-quick-'+uuid.uuid4().hex+'.py'
    print('正在连接 Jetson '+HOST+'…',flush=True)
    try:
        client,password=connect();report['connected']=True
        source=ROOT/'tools/jetson_camera_probe.py'
        with client.open_sftp() as ftp:
            ftp.put(str(source),remote)
            with ftp.file(remote,'rb') as stream:
                if hashlib.sha256(stream.read()).digest()!=hashlib.sha256(source.read_bytes()).digest():
                    raise RuntimeError('检查脚本上传校验失败')
        def probe(options):
            value=command(client,password,'/usr/bin/python3 '+shlex.quote(remote)+' '+options)
            data=json.loads(value.strip().splitlines()[-1])
            if not data.get('ok'):raise RuntimeError(data.get('error','检查失败'))
            return data
        report.update(probe('--status'))
        if args.preview:
            print('已连接，正在并行读取空闲相机画面…',flush=True)
            with ThreadPoolExecutor(max_workers=3) as pool:
                jobs={}
                for index,row in enumerate(report['cameras'],1):
                    if row.get('busy') is not False:
                        row['preview_error']='设备占用或占用状态未知，未打开';continue
                    jobs[pool.submit(probe,'--preview '+shlex.quote(row['path']))]=(index,row)
                for future in as_completed(jobs):
                    index,row=jobs[future]
                    try:
                        result=future.result();path=folder/('camera-%d.jpg'%index)
                        path.write_bytes(base64.b64decode(result['jpeg'],validate=True))
                        row.update(image=str(path.resolve()),capture_ms=result['ms'],width=result['width'],height=result['height'])
                    except Exception as exc:row['preview_error']=str(exc)
    except Exception as exc:
        report['error']=str(exc)
    finally:
        if client is not None:
            try:
                with client.open_sftp() as ftp:ftp.remove(remote)
            except Exception:pass
            client.close()
    report['elapsed_seconds']=round(time.monotonic()-started,2)
    (folder/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    text=summarize(report)
    (folder/'检查结果.txt').write_text(text,encoding='utf-8-sig')
    print(text+'\n\n结果目录：'+str(folder.resolve()),flush=True)
    return 1 if report.get('error') else 0


if __name__=='__main__':sys.exit(main())
