"""部署专用试抓服务和电脑识别；只启动监听，不发送发车或抓取指令。"""
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys
import time
from build_raw_pick_runtime import build,enable_trial
from motion_vision_ui import connect,command
from start_hybrid_workers import start
from release_identity import source_files

ROOT=Path(__file__).resolve().parents[1]
BASE='/home/rylantu/vision/raw-pick-trial'
SERVICE='swust-raw-pick-trial'


def main():
    config,report=enable_trial(*build())
    # 抓取始终本机；扫码和三圆分别由电脑18978/18982处理。
    config['worker_url']=None
    config['worker_image_codec']='jpeg'
    local=ROOT/'output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json'
    local.write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf8')
    start()
    client,password=connect()
    try:
        stamp=time.strftime('%Y%m%d-%H%M%S')
        release=BASE+'-'+stamp
        backup=BASE+'-before-'+stamp+'.tar.gz'
        command(client,password,'if test -d '+BASE+'; then tar -czf '+backup+' -C /home/rylantu/vision raw-pick-trial; fi; mkdir -p '+release)
        held=ROOT/'output/two-camera-calibration-20261029/held_station_manual_motion.json'
        files=source_files(ROOT/'vision')+[local,held]
        color=ROOT/'vision/color_calibration.json'
        if color.exists():files.append(color)
        else:
            # 本地不存在时保留此前上传的实车颜色配置；后续摘要会检查电脑与Jetson一致。
            command(client,password,'if test -f '+BASE+'/color_calibration.json; then cp -p '+
                    BASE+'/color_calibration.json '+release+'/color_calibration.json; fi')
        hashes={}
        token=(ROOT/'tmp/station-motion-token.txt').read_text().strip()
        with client.open_sftp() as ftp:
            for source in files:
                remote=release+'/'+source.name
                ftp.put(str(source),remote)
                digest=hashlib.sha256(source.read_bytes()).hexdigest()
                with ftp.file(remote,'rb') as f:
                    if hashlib.sha256(f.read()).hexdigest()!=digest:raise RuntimeError('上传校验失败：'+source.name)
                hashes[source.name]=digest
            env=('SWUST_RAW_PICK_TRIAL=1\nSWUST_DYNAMIC_CONFIG='+release+'/'+local.name+
                 '\nSWUST_RAW_PICK_ARCHIVE=\nSWUST_AUTO_SAVE_IMAGES=0\nSWUST_QR_DIAGNOSTICS=0'+
                 '\nSWUST_GRIPPER_EXPOSURE_US=1500'+
                 '\nSWUST_GRIPPER_PHASE_EXPOSURE=1'+
                 '\nSWUST_GRIPPER_BLUE_EXPOSURE_US=1500'+
                 '\nSWUST_VISION_BAUD=115200\nSWUST_QR_ONLY=0\nSWUST_QR_NATIVE_MJPEG=1\n'+
                 'SWUST_QR_EXPOSURE_US=2000\nSWUST_QR_WORKER_URL=http://192.168.31.249:18978\n'+
                 'SWUST_STATION_BATCH_URL=http://192.168.31.249:18982\nSWUST_STATION_LOCAL_BATCH=0\nSWUST_STATION_REMOTE_ONLY=1\n'+
                 'SWUST_WORKER_TOKEN='+token+'\n')
            with ftp.file(release+'/trial.env','w') as f:f.write(env)
            ftp.chmod(release+'/trial.env',0o600)
            with ftp.file(release+'/manifest.json','w') as f:f.write(json.dumps(hashes,indent=2))
        # 发布文件与清单落盘后再验收、切换，避免尚在缓存中就报告部署完成。
        command(client,password,'sync')
        # 离线校验不打开相机/串口；PC探测只访问健康接口。
        check="""import json,os
from urllib.request import Request,urlopen
from dynamic_pick_service import DynamicPickService
from dynamic_inference import calibration_digest
from release_identity import source_digest
c=json.load(open('dynamic_pick_calibration.trial.json'))
s=DynamicPickService(None,None,c,calibration_trial=True);s.load()
assert not c.get('worker_url')
token=dict(line.rstrip().split('=',1) for line in open('trial.env') if '=' in line)['SWUST_WORKER_TOKEN']
for port,capability in [(18978,'qr-native-v1'),(18982,None)]:
    with urlopen(Request('http://192.168.31.249:%s/health'%port,headers={'Authorization':'Bearer '+token}),timeout=3) as response:
        health=json.load(response)
    assert health.get('serial_owner') is False
    if capability:assert capability in health.get('capabilities',[])
    else:assert health.get('version')=='held-station-batch-v1'
print('HYBRID CONFIG OK: PICK LOCAL; QR AND STATION PC; BOTH HEALTH CHECKS PASSED')
"""
        print(command(client,password,'cd '+release+' && /usr/bin/python3 -c '+shlex.quote(check)))
        print(command(client,password,'cd '+release+' && /usr/bin/python3 motion_station_entry.py --config '+held.name+' --check-only'))
        print(command(client,password,'cd '+release+' && /usr/bin/python3 -m unittest '
                      'test_rule_stop_centers test_indexed_stop_pick test_dot_grasp_mapping test_indexed_travel_runtime '
                      'test_overview_color_priority test_circular_search test_fixed_near_pick '
                      'test_archive_storage test_manual_photo '
                      'test_keepalive_http test_station_batch test_station_image_retry '
                      'test_positioning_uvc test_material_circle_fast.FastCircleTests.test_red_rim_ignores_internal_highlight_and_clipped_target '
                      'test_material_circle_fast.FastCircleTests.test_close_red_rim_keeps_full_outline_beyond_high_pose_size'))
        names=['swust-motion-raw','swust-vision','swust-dual-camera-calibration',
               'swust-station-motion-test','swust-motion-station-trial',SERVICE]
        previous=command(client,password,'systemctl is-active '+' '.join(names)+' || true').splitlines()
        active_conflicts=[name for name,state in zip(names[:-1],previous[:-1]) if state=='active']
        unit=('[Unit]\nDescription=SWUST indexed raw pick trial\nAfter=network-online.target\n[Service]\n'
              'Type=simple\nUser=rylantu\nSupplementaryGroups=dialout\nWorkingDirectory='+release+
              '\nEnvironmentFile='+release+'/trial.env\nExecStart=/usr/bin/python3 -u '+release+
              '/motion_station_entry.py --config '+release+'/'+held.name+'\nRestart=on-failure\nRestartSec=3\n')
        # 开机版在 /etc，优先级高于 /run。更新已安装的单元，保留原有开机链接。
        installed_unit='/etc/systemd/system/'+SERVICE+'.service'
        persistent=command(client,password,'if test -f '+installed_unit+'; then printf yes; fi').strip()=='yes'
        unit_path=installed_unit  # 正式视觉持久安装，部署时明确开启自启动。
        unit+='\n[Install]\nWantedBy=multi-user.target\n'
        old_unit=command(client,password,'if test -f '+unit_path+'; then cat '+unit_path+'; elif test -f /run/systemd/system/'+SERVICE+'.service; then cat /run/systemd/system/'+SERVICE+'.service; fi')
        with client.open_sftp() as ftp:
            with ftp.file(release+'/'+SERVICE+'.service','w') as f:f.write(unit)
            if old_unit:
                with ftp.file(release+'/previous.service','w') as f:f.write(old_unit)
        try:
            command(client,password,'cp '+release+'/'+SERVICE+'.service '+unit_path+
                    ' && systemctl daemon-reload && '+
                    ('systemctl stop '+' '.join(active_conflicts) if active_conflicts else 'true')+
                    ' && systemctl enable '+SERVICE+' && systemctl restart '+SERVICE,True)
            if command(client,password,'systemctl is-enabled '+SERVICE).strip()!='enabled':
                raise RuntimeError('Jetson正式视觉开机启动未生效')
            time.sleep(2)
            print(command(client,password,'systemctl is-active '+SERVICE))
            command(client,password,'printf %s '+shlex.quote(release)+' > '+BASE+'-current')
            command(client,password,'sync')
        except Exception:
            command(client,password,'systemctl stop '+SERVICE+'; '+
                ('cp '+release+'/previous.service '+unit_path if old_unit else
                 'rm -f '+unit_path)+'; systemctl daemon-reload',True)
            for name,state in zip(names,previous):
                if state=='active':command(client,password,'systemctl start '+name,True)
            raise
        print('Release: '+release+'\nBackup: '+backup+'\nVerified files: '+str(len(hashes)))
        print('Listener started; no start/grasp command sent; formal vision autostart enabled.')
    finally:client.close()


if __name__=='__main__':main()
