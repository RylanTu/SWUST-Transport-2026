"""现有start_vision的扫码连接配置：复用18978 worker与swust-vision，不发运动指令。"""
import argparse,json,os,re,shlex,subprocess,sys,time
from pathlib import Path
from urllib.request import Request,urlopen
import paramiko
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from deploy_dual_camera_calibration import Pinned

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--local-only',action='store_true');args=parser.parse_args()
    token_path=ROOT/'tmp/station-motion-token.txt'
    if not token_path.exists():
        import secrets
        token_path.write_text(secrets.token_hex(32),encoding='utf8')
    token=token_path.read_text().strip()
    url='http://192.168.31.249:18978'
    def health():
        with urlopen(Request(url+'/health',headers={'Authorization':'Bearer '+token}),timeout=2) as r:return json.load(r)
    try:status=health()
    except OSError:status=None
    sys.path.insert(0,str(ROOT/'vision'))
    from release_identity import source_digest
    if status is not None and status.get('source_sha256')!=source_digest(ROOT/'vision'):
        from start_raw_pick_worker import POWERSHELL
        pid=int((ROOT/'output/dynamic-qr-check-20261107/qr-worker.pid').read_text())
        query=f'Get-CimInstance Win32_Process -Filter "ProcessId={pid}" | Select-Object ProcessId,ExecutablePath,CommandLine | ConvertTo-Json -Compress'
        row=json.loads(subprocess.run([str(POWERSHELL),'-NoProfile','-Command',query],capture_output=True,text=True,encoding='utf8',check=True).stdout or '{}')
        line=str(row.get('CommandLine','')).replace('\\','/').lower()
        if not (row.get('ProcessId')==pid and str(ROOT/'vision/station_precision_worker.py').replace('\\','/').lower() in line
                and '--port 18978' in line and str(token_path).replace('\\','/').lower() in line
                and Path(row.get('ExecutablePath','')).name.lower() in ('python.exe','pythonw.exe')):
            raise RuntimeError('扫码服务版本过旧且进程身份不符，未终止未知进程')
        subprocess.run(['taskkill','/PID',str(pid),'/T','/F'],capture_output=True,check=True)
        status=None
    if status is None:
        # 不终止未知的旧服务；若端口被旧服务占用，健康验收会明确报错。
        folder=ROOT/'output/dynamic-qr-check-20261107';folder.mkdir(exist_ok=True)
        with open(folder/'worker.stdout.log','ab') as out,open(folder/'worker.stderr.log','ab') as err:
            process=subprocess.Popen([sys.executable,'-u',str(ROOT/'vision/station_precision_worker.py'),'--host','192.168.31.249','--port','18978','--token-file',str(token_path)],stdout=out,stderr=err,creationflags=subprocess.CREATE_NO_WINDOW if os.name=='nt' else 0)
        status=None
        for _ in range(40):
            if process.poll() is not None:raise RuntimeError('电脑worker未启动，请检查worker.stderr.log；未停止任何旧进程')
            try:status=health();break
            except OSError:time.sleep(.25)
        if not status:raise RuntimeError('电脑worker健康检查失败')
        (folder/'qr-worker.pid').write_text(str(process.pid))
    if 'qr-native-v1' not in status.get('capabilities',[]) or status.get('serial_owner') is not False:
        raise RuntimeError('当前18978服务不支持qr-native-v1，请先关闭原视觉窗口并重启；未强制终止旧服务')
    print('原电脑视觉服务已就绪：18978 /qr',flush=True)
    if args.local_only:return
    source=(ROOT/'tools/start_dual_camera_calibration.ps1').read_text(encoding='utf-8-sig')
    password=re.search(r"ConvertTo-SecureString\s+['\"]([^'\"]+)['\"]",source,re.I).group(1)
    c=paramiko.SSHClient();c.set_missing_host_key_policy(Pinned())
    try:
        c.connect('192.168.31.13',username='rylantu',password=password,timeout=8,auth_timeout=8,allow_agent=False,look_for_keys=False)
        def command(cmd,admin=False):
            stdin,out,err=c.exec_command(('sudo -S -p "" sh -c '+shlex.quote(cmd)) if admin else cmd,timeout=30)
            if admin:stdin.write(password+'\n');stdin.flush()
            out.channel.set_combine_stderr(True);data=out.read().decode()
            if out.channel.recv_exit_status():raise RuntimeError(data)
            return data
        stamp=time.strftime('%Y%m%d-%H%M%S')
        folder='/home/rylantu/vision/releases/qr-'+stamp
        command('mkdir -p '+folder)
        ftp=c.open_sftp()
        for source in sorted((ROOT/'vision').glob('*.py')):
            if not source.name.startswith('test_'):
                ftp.put(str(source),folder+'/'+source.name)
        # 沿用原服务参数文件，绝不使用示例配置覆盖已标定数据。
        command('for f in /home/rylantu/vision/*.json; do test ! -f "$f" || cp -p "$f" '+folder+'/; done')
        command('cd '+folder+' && /usr/bin/python3 -c '+shlex.quote("import serial, SWUST2026; from pyzbar.pyzbar import decode; print('IMPORT OK')"))
        # 先从Jetson验证原电脑worker；网络未通时不切换串口服务。
        probe="import json; from urllib.request import Request,urlopen; r=json.load(urlopen(Request("+repr(url+'/health')+",headers={'Authorization':"+repr('Bearer '+token)+"}),timeout=3)); assert 'qr-native-v1' in r['capabilities']; print('PC QR CONNECTED')"
        print(command('/usr/bin/python3 -c '+shlex.quote(probe)),flush=True)
        config='[Service]\nExecStart=\nExecStart=/usr/bin/python3 -u '+folder+'/SWUST2026.py\nWorkingDirectory='+folder+'\nEnvironment=SWUST_QR_ONLY=1\nEnvironment=SWUST_QR_NATIVE_MJPEG=1\nEnvironment=SWUST_RECOGNITION_CAMERA=/dev/v4l/by-path/platform-70090000.xusb-usb-0:2.2:1.0-video-index0\nEnvironment=SWUST_VISION_BAUD=115200\nEnvironment=SWUST_QR_WORKER_URL='+url+'\nEnvironment=SWUST_WORKER_TOKEN='+token+'\n'
        with ftp.file(folder+'/qr-connection.conf','w') as f:f.write(config)
        ftp.chmod(folder+'/qr-connection.conf',0o600)
        # 本次启动覆盖环境，重启失效；不改变任何服务开机启动设置。
        command('mkdir -p /run/systemd/system/swust-vision.service.d && cp '+folder+'/qr-connection.conf /run/systemd/system/swust-vision.service.d/90-qr-test.conf && systemctl daemon-reload && systemctl stop swust-motion-raw swust-dual-camera-calibration swust-station-motion-test && systemctl restart swust-vision',True)
        time.sleep(2)
        print(command('systemctl is-active swust-vision && journalctl -u swust-vision -n 6 --no-pager'),flush=True)
        print('动态扫码准备完毕；请手动发车。原路线到原料区停止，无抓放。',flush=True)
    finally:c.close()

if __name__=='__main__':main()
