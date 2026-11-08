"""仅本地打包人工接受的三圆纯运动试用；不连接设备、不启动服务。"""
import hashlib
import json
import shutil
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'vision'))
from held_station_profile import load_held_station

def prepare():
    source=ROOT/'output/two-camera-calibration-20261029/held_station_manual_motion.json'
    data=json.loads(source.read_text(encoding='utf8'))
    load_held_station(data['pickup_yaw_deg'],source,allow_manual=True)
    folder=ROOT/'output/motion-station-trial-local'
    folder.mkdir(parents=True,exist_ok=True)
    for p in (ROOT/'vision').glob('*.py'):
        if not p.name.startswith('test_'): shutil.copy2(p,folder/p.name)
    shutil.copy2(source,folder/source.name)
    unit='[Unit]\nDescription=SWUST motion-only station trial (manual acceptance, unvalidated)\nAfter=network-online.target\nConflicts=swust-dual-camera-calibration.service swust-vision.service swust-station-motion-test.service\n[Service]\nType=simple\nUser=rylantu\nSupplementaryGroups=dialout\nWorkingDirectory=/home/rylantu/vision/motion-station-trial\nExecStart=/usr/bin/python3 /home/rylantu/vision/motion-station-trial/motion_station_entry.py --config /home/rylantu/vision/motion-station-trial/held_station_manual_motion.json\nRestart=on-failure\nRestartSec=3\nStandardOutput=journal\nStandardError=journal\n'
    (folder/'swust-motion-station-trial.service').write_text(unit,encoding='utf8')
    files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in folder.iterdir() if p.is_file() and p.name!='manifest.json'}
    (folder/'manifest.json').write_text(json.dumps(dict(acceptance='manual_unvalidated',baud=115200,files=files),indent=2),encoding='utf8')
    print(folder)

if __name__=='__main__': prepare()
