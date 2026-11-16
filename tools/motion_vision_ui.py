"""桌面纯运动视觉入口：部署/启动、只读状态；没有发车或机构运动按钮。"""
import json, os, queue, re, shlex, socket, subprocess, sys, threading, time
from pathlib import Path
import paramiko
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from deploy_dual_camera_calibration import Pinned
HOST='192.168.31.13'
PC_HOST='192.168.31.249'
SERVICE='swust-motion-station-trial'
REMOTE='/home/rylantu/vision/motion-station-trial'


def raw_pick_mode():
    """试抓和完整比赛都需要支持 V5 抓取的视觉服务。"""
    config = (ROOT / 'firmware/app/robot_config.h').read_text(encoding='utf8')

    def enabled(name):
        match = re.search(r'^\s*#define\s+' + name + r'\s+([01])\b', config, re.M)
        if not match:
            raise RuntimeError(f'无法确定 {name}，请检查当前固件配置')
        return match.group(1) == '1'

    if enabled('NAV_RAW_PICK_TEST'):
        return True
    # 默认 DYNAMIC_GRASP_ENABLED 为 !BASIC_MOTION_ONLY。
    override = re.search(r'^#ifndef DYNAMIC_GRASP_ENABLED\s*\n'
                         r'#define DYNAMIC_GRASP_ENABLED ([01])\b', config, re.M)
    return override.group(1) == '1' if override else not enabled('BASIC_MOTION_ONLY')


def connect():
    source=(ROOT/'tools/start_dual_camera_calibration.ps1').read_text(encoding='utf-8-sig')
    match=re.search(r"ConvertTo-SecureString\s+['\"]([^'\"]+)['\"]",source,re.I)
    if not match: raise RuntimeError('找不到已有Jetson凭据，请检查标定启动配置')
    password=match.group(1)
    client=paramiko.SSHClient();client.set_missing_host_key_policy(Pinned())
    client.connect(HOST,username='rylantu',password=password,timeout=8,auth_timeout=8,allow_agent=False,look_for_keys=False)
    return client,password


def command(client,password,text,admin=False):
    shell=('sudo -S -p "" sh -c '+shlex.quote(text)) if admin else text
    i,o,e=client.exec_command(shell,timeout=40)
    if admin: i.write(password+'\n');i.flush()
    o.channel.set_combine_stderr(True)
    result=o.read().decode('utf8','replace')
    if o.channel.recv_exit_status(): raise RuntimeError(result.strip() or '远端命令失败')
    return result


def pc_worker_ports(raw_mode):
    return (18978, 18982)


def check_jetson_worker_connection(client, password, raw_mode):
    ports = pc_worker_ports(raw_mode)
    script = (
        'import socket\n'
        f'for port in {ports!r}:\n'
        '    try:\n'
        f'        socket.create_connection(({PC_HOST!r}, port), 2).close()\n'
        '    except OSError as exc:\n'
        '        raise SystemExit("Jetson 无法连接电脑端口 {}: {}".format(port, exc))\n'
    )
    command(client, password, 'python3 -c '+shlex.quote(script))


def deploy(log, force_update=False):
    if raw_pick_mode():
        from start_hybrid_workers import start
        start(log)
        client,password=connect()
        try:
            active=command(client,password,'systemctl is-active swust-raw-pick-trial || true').strip()
            same_config=False
            same_source=False
            same_routing=False
            if active=='active':
                release=command(client,password,'cat /home/rylantu/vision/raw-pick-trial-current').strip()
                with client.open_sftp() as ftp:
                    with ftp.file(release+'/dynamic_pick_calibration.trial.json') as remote:
                        same_config=json.loads(remote.read())==json.loads((ROOT/'output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json').read_text(encoding='utf8'))
                    with ftp.file(release+'/trial.env') as remote:
                        routing=dict(line.split('=',1) for line in remote.read().decode('utf8').splitlines() if '=' in line)
                    same_routing=(routing.get('SWUST_QR_WORKER_URL')=='http://192.168.31.249:18978' and
                                  routing.get('SWUST_STATION_BATCH_URL')=='http://192.168.31.249:18982' and
                                  routing.get('SWUST_STATION_LOCAL_BATCH')=='0')
                    from release_identity import source_manifest
                    expected_sources = source_manifest(ROOT/'vision')
                    try:
                        with ftp.file(release+'/manifest.json') as remote:
                            manifest = json.loads(remote.read())
                        remote_sources = {name: digest for name,digest in manifest.items() if name.endswith('.py')}
                        same_source = remote_sources == expected_sources
                    except (OSError, ValueError, AttributeError):
                        pass
        finally:client.close()
        if active=='active' and same_config and same_source and same_routing and not force_update:
            check_client,check_password=connect()
            try:check_jetson_worker_connection(check_client,check_password,True)
            finally:check_client.close()
            log('混合视觉已就绪：抓取在 Jetson，扫码与三圆在电脑。')
            return
        log('正在部署扫码、三圆与三停位试抓服务')
        proc=subprocess.run([sys.executable,str(ROOT/'tools/deploy_raw_pick_trial.py')],
            cwd=ROOT,capture_output=True,text=True,encoding='utf8',errors='replace',
            env={**os.environ,'PYTHONUTF8':'1','PYTHONIOENCODING':'utf-8'},
            creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        if proc.returncode:raise RuntimeError(proc.stdout+proc.stderr)
        log(proc.stdout);return
    for script,args in [('prepare_motion_station_trial.py',[]),('configure_qr_connection.py',['--local-only']),('start_station_batch_worker.py',[])]:
        log('正在准备 '+script)
        proc=subprocess.run([sys.executable,str(ROOT/'tools'/script)]+args,cwd=ROOT,capture_output=True,text=True,encoding='utf8',errors='replace',
            env={**os.environ,'PYTHONUTF8':'1','PYTHONIOENCODING':'utf-8'},creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        if proc.returncode: raise RuntimeError(proc.stdout+proc.stderr)
    client,password=connect()
    try:
        check_jetson_worker_connection(client, password, False)
        if not force_update and command(client,password,'systemctl is-active '+SERVICE+' || true').strip()=='active':
            log('联调服务已运行：仅连接状态界面，不重启正在执行的任务。')
            return
        log('已连接Jetson，正在上传扫码与三圆试用程序')
        # 先在独立目录完成上传和检查，之后才切换服务。
        release=REMOTE+'-'+time.strftime('%Y%m%d-%H%M%S')
        command(client,password,'mkdir -p '+shlex.quote(release))
        folder=ROOT/'output/motion-station-trial-local'
        with client.open_sftp() as ftp:
            for file in folder.iterdir():
                if file.is_file(): ftp.put(str(file),release+'/'+file.name)
            token=(ROOT/'tmp/station-motion-token.txt').read_text().strip()
            with ftp.file(release+'/qr.env','w') as f:
                f.write('SWUST_QR_WORKER_URL=http://192.168.31.249:18978\nSWUST_WORKER_TOKEN='+token+'\n')
            ftp.chmod(release+'/qr.env',0o600)
            unit=(folder/(SERVICE+'.service')).read_text(encoding='utf8').replace(REMOTE,release)
            unit=unit.replace('[Service]','[Service]\nEnvironmentFile='+release+'/qr.env')
            with ftp.file(release+'/'+SERVICE+'.service','w') as f:f.write(unit)
        command(client,password,'cd '+shlex.quote(release)+' && /usr/bin/python3 -c '+shlex.quote('import serial, SWUST2026, motion_station_entry')+' && /usr/bin/python3 motion_station_entry.py --config held_station_manual_motion.json --check-only')
        # 记录原服务状态，启动失败恢复；不更改开机启动设置。
        previous=command(client,password,'systemctl is-active swust-vision swust-dual-camera-calibration swust-station-motion-test swust-motion-raw '+SERVICE+' || true').splitlines()
        names=['swust-vision','swust-dual-camera-calibration','swust-station-motion-test','swust-motion-raw',SERVICE]
        old_unit=command(client,password,'systemctl cat '+SERVICE+' 2>/dev/null || true')
        try:
            command(client,password,'cp '+shlex.quote(release+'/'+SERVICE+'.service')+' /run/systemd/system/'+SERVICE+'.service && systemctl daemon-reload && systemctl stop swust-motion-raw swust-vision swust-dual-camera-calibration swust-station-motion-test && systemctl restart '+SERVICE,True)
            time.sleep(2)
            command(client,password,'systemctl is-active '+SERVICE)
            command(client,password,'printf %s '+shlex.quote(release)+' > '+shlex.quote(REMOTE+'-current'))
        except Exception:
            command(client,password,'systemctl stop '+SERVICE+'; rm -f /run/systemd/system/'+SERVICE+'.service; systemctl daemon-reload',True)
            # 老试用unit存在时保留文本用于恢复，不将失败当成功。
            if old_unit:
                with client.open_sftp() as ftp:
                    with ftp.file(release+'/previous.service','w') as f:f.write(old_unit)
                command(client,password,'cp '+shlex.quote(release+'/previous.service')+' /run/systemd/system/'+SERVICE+'.service && systemctl daemon-reload',True)
            for name,state in zip(names,previous):
                if state=='active': command(client,password,'systemctl start '+name,True)
            raise
        log('启动完成。请用主控屏幕手动发车；本窗口不会发车。')
    finally: client.close()


def restart_vision(log):
    """人工停车后重启当前入口，不部署、不切换模式、不发运动指令。"""
    from start_hybrid_workers import start
    start(log)
    client,password=connect()
    try:
        service='swust-raw-pick-trial' if raw_pick_mode() else SERVICE
        log('正在重启 Jetson 视觉服务…')
        command(client,password,'systemctl restart '+service,True)
        time.sleep(2)
        if command(client,password,'systemctl is-active '+service).strip()!='active':
            raise RuntimeError('视觉服务未就绪，请检查日志')
        check_jetson_worker_connection(client,password,raw_pick_mode())
        log('视觉服务已重启，电脑连接正常；等待车上启动。')
    finally:client.close()


def read_status():
    client,password=connect()
    try:
        raw_mode=raw_pick_mode()
        service='swust-raw-pick-trial' if raw_mode else SERVICE
        remote='/home/rylantu/vision/raw-pick-trial' if raw_mode else REMOTE
        active=command(client,password,'systemctl is-active '+service+' || true').strip()
        release=command(client,password,'cat '+shlex.quote(remote+'-current')+' 2>/dev/null || true').strip()
        result={'service':active,'raw_pick_mode':raw_mode}
        if release.startswith(remote+'-') and re.fullmatch(r'[A-Za-z0-9_./-]+',release):
            raw=command(client,password,'cat '+shlex.quote(release+'/trial-status.json')+' 2>/dev/null || true')
            if raw: result.update(json.loads(raw))
            if raw_mode and result.get('visual_phase','').startswith('raw_pick'):
                folder=release+'/raw-pick-frames/'
                if result.get('archive_root')=='/home/rylantu/vision/runtime-archive/raw-pick-frames':
                    folder=result['archive_root']+'/'
                try:
                    with client.open_sftp() as ftp:
                        with ftp.file(folder+'latest.json','rb') as source:
                            capture=json.loads(source.read())
                        if re.fullmatch(r'\d{1,20}',capture.get('frame','')):
                            with ftp.file(folder+capture['frame']+'.jpg','rb') as source:
                                result['grasp_frame']=(capture,source.read())
                except (OSError,ValueError):
                    pass  # 第一帧尚未保存时，状态和日志照常显示。
        missing_ports = []
        for port in pc_worker_ports(raw_mode):
            try:
                with socket.create_connection((PC_HOST, port), timeout=.35):
                    pass
            except OSError:
                missing_ports.append(port)
        result['pc_missing_ports'] = missing_ports
        result['log']=command(client,password,'journalctl -u '+service+' -n 12 --no-pager -o cat')
        return result
    finally: client.close()


def main():
    import tkinter as tk
    from tkinter import ttk
    # 同一桌面入口只运行一个窗口，避免重复部署争抢串口服务。
    import ctypes
    mutex=ctypes.windll.kernel32.CreateMutexW(None,False,'Local\\SWUSTMotionVisionUI') if os.name=='nt' and '--preview' not in sys.argv else None
    if mutex and ctypes.windll.kernel32.GetLastError()==183:
        from tkinter import messagebox
        messagebox.showinfo('SWUST','联调窗口已经打开，请使用已有窗口。')
        return
    from motion_vision_dashboard import run_dashboard
    # 仅展示本地历史结果，供界面检查；不会启动服务或连接设备。
    preview='--preview' in sys.argv
    if not preview:
        pythonw=Path(sys.executable).with_name('pythonw.exe')
        subprocess.Popen([str(pythonw if pythonw.exists() else sys.executable),
                          str(ROOT/'tools/vision_standby.py')],cwd=ROOT,
                         creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    snapshot=None
    if '--snapshot' in sys.argv:
        snapshot=sys.argv[sys.argv.index('--snapshot')+1]
    sys.path.insert(0,str(ROOT/'vision'))
    run_dashboard(preview=preview,snapshot=snapshot)

if __name__=='__main__':main()
