"""本机供电对比：固定留档输入，离线重放正式五帧算法；不连接设备。"""
import argparse
import ctypes
import hashlib
import json
import os
import platform
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'vision'),str(ROOT/'tools')]
import cv2
import numpy as np
from PIL import Image
from station_result_view import ARCHIVE, PROFILE, load_result
from station_refinement import refinement_scope
from station_batch_protocol import average_centers, profile_digest
from vision_targets import station_view
from station_ring import find_station_center

OUT=ROOT/'output/power-vision-benchmark'
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def power_status():
    if os.name!='nt':return {}
    class Status(ctypes.Structure):
        _fields_=[('ac',ctypes.c_ubyte),('flags',ctypes.c_ubyte),('percent',ctypes.c_ubyte),('reserved',ctypes.c_ubyte),('life',ctypes.c_ulong),('full',ctypes.c_ulong)]
    s=Status()
    ctypes.windll.kernel32.GetSystemPowerStatus(ctypes.byref(s))
    plan=subprocess.run(['powercfg','/getactivescheme'],capture_output=True).stdout.decode(errors='replace').strip()
    return dict(ac_line=s.ac,battery_percent=s.percent,power_plan=plan)

def summary(values):
    return dict(median_ms=round(float(np.median(values)),2),p95_ms=round(float(np.percentile(values,95)),2),max_ms=round(max(values),2))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label',choices=['ac','powerbank','battery','smoke'],required=True)
    parser.add_argument('--seconds',type=float,default=30,help='每种识别算法至少运行秒数，默认各30秒')
    parser.add_argument('--new-dataset',action='store_true',help='重建固定数据清单；之后三种供电必须全部重测')
    args=parser.parse_args()
    if args.seconds<=0:parser.error('seconds必须大于0')
    OUT.mkdir(parents=True,exist_ok=True)
    manifest=OUT/'dataset.json'
    if args.new_dataset or not manifest.exists():
        config=json.loads(PROFILE.read_text(encoding='utf8'))
        calibration=profile_digest(config['camera'],config['target'])
        batches=[]
        for result in sorted(ARCHIVE.glob('*/result.json'),reverse=True):
            frames=[result.parent/f'frame-{i}.jpg' for i in range(5)]
            if all(f.exists() for f in frames) and json.loads(result.read_text(encoding='utf8')).get('calibration_sha256')==calibration:
                batches.append(str(result.relative_to(ROOT)))
            if len(batches)==3:break
        if not batches:raise RuntimeError('没有与当前标定一致的完整五帧留档')
        files=[PROFILE]+[ROOT/b for b in batches]+[ROOT/b.parent/f'frame-{i}.jpg' for b in map(Path,batches) for i in range(5)]
        manifest.write_text(json.dumps(dict(batches=batches,hashes={str(f.relative_to(ROOT)):digest(f) for f in files}),indent=2),encoding='utf8')
    data=json.loads(manifest.read_text(encoding='utf8'))
    for path,expected in data['hashes'].items():
        if not (ROOT/path).exists() or digest(ROOT/path)!=expected:
            raise RuntimeError('固定测试输入已变更：'+path+'；请--new-dataset后重测三种供电')
    config=json.loads(PROFILE.read_text(encoding='utf8'))
    batches=[[ (ROOT/b).parent.joinpath(f'frame-{i}.jpg').read_bytes() for i in range(5)] for b in data['batches']]
    cv2.setNumThreads(1)
    # 与正式worker一致：映射预热、五线程、每个任务独立设置算法上下文。
    station_view(np.zeros((1080,1920,3),np.uint8),True,config['target'],config['camera'])
    def detect(blob,mode):
        frame=cv2.imdecode(np.frombuffer(blob,np.uint8),cv2.IMREAD_COLOR)
        view=station_view(frame,True,config['target'],config['camera'])
        with refinement_scope(mode):r=find_station_center(view,target=config['target'])
        return [float(r['u']),float(r['v'])] if r and r.get('kind','center')=='center' else None
    result=dict(label=args.label,time=time.strftime('%Y-%m-%d %H:%M:%S'),dataset_sha256=digest(manifest),python=sys.version,platform=platform.platform(),power_start=power_status(),algorithms={},display={})
    sources=['vision/station_ring.py','vision/station_refinement.py','vision/vision_targets.py','tools/station_result_view.py','tools/benchmark_power_vision.py']
    result['source_hashes']={name:digest(ROOT/name) for name in sources}
    with ThreadPoolExecutor(max_workers=5) as pool:
        for mode in ('edge','polar'):
            for _ in range(2):list(pool.map(lambda b:detect(b,mode),batches[0]))
            started=time.perf_counter();times=[];ok=0;centers=[]
            while time.perf_counter()-started<args.seconds or len(times)<3:
                blobs=batches[len(times)%len(batches)]
                t=time.perf_counter();points=list(pool.map(lambda b:detect(b,mode),blobs))
                try:center=average_centers(points);ok+=1
                except ValueError:center=None
                times.append((time.perf_counter()-t)*1000);centers.append(center)
            elapsed=time.perf_counter()-started
            result['algorithms'][mode]=dict(**summary(times),batches=len(times),valid_batches=ok,frames_per_second=round(5*len(times)/elapsed,2),samples_ms=times,centers=centers)
            print(mode,summary(times),'有效批次',f'{ok}/{len(times)}',flush=True)
    # UI源图读取/标记/缩放的CPU开销；不声称测到了Tk呈现或GPU帧率。
    for overlay in (False,True):
        times=[]
        for i in range(30):
            t=time.perf_counter()
            image,_=load_result(ROOT/data['batches'][i%len(batches)],i%5,overlay)
            image.thumbnail((1200,675),Image.Resampling.LANCZOS)
            times.append((time.perf_counter()-t)*1000)
        key='overlay' if overlay else 'raw'
        result['display'][key]=dict(**summary(times),samples_ms=times)
        print('画面准备',key,summary(times),flush=True)
    result['power_end']=power_status()
    path=OUT/(args.label+'-'+time.strftime('%Y%m%d-%H%M%S')+'.json')
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    rows=['供电,算法,中位ms,P95ms,最大ms,有效批次,总批次,图像吞吐fps']
    for label in ('ac','powerbank','battery'):
        compatible=[]
        for f in sorted(OUT.glob(label+'-*.json'),reverse=True):
            old=json.loads(f.read_text(encoding='utf8'))
            if old['dataset_sha256']==result['dataset_sha256'] and old['source_hashes']==result['source_hashes']:
                compatible.append(old);break
        for old in compatible:
            for mode,r in old['algorithms'].items():
                rows.append(f"{label},{mode},{r['median_ms']},{r['p95_ms']},{r['max_ms']},{r['valid_batches']},{r['batches']},{r['frames_per_second']}")
    (OUT/'comparison.csv').write_text('\n'.join(rows)+'\n',encoding='utf-8-sig')
    print('结果：',path,'\n对比：',OUT/'comparison.csv')
    print('仅测本机热运行处理；不含相机曝光、USB、网络、Tk实际呈现和机器人动作。充电宝类型以人工标签为准。')

if __name__=='__main__':main()
