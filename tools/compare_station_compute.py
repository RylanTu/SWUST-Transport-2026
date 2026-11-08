"""临时只读性能对比。不会访问运动串口或修改运行配置。"""
import argparse,json,base64,time,sys,os
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'vision'))
from held_station_profile import load_held_station
from vision_targets import station_view
from station_ring import find_station_center

def calculate(frames,cfg,workers):
    def one(frame):
        view=station_view(frame,True,cfg['target'],cfg['camera'])
        r=find_station_center(view,target=cfg['target'])
        return None if r is None else [r['u'],r['v']]
    if workers==1:
        results=[];previous=None
        for frame in frames:
            view=station_view(frame,True,cfg['target'],cfg['camera'])
            r=find_station_center(view,target=cfg['target'],previous=previous)
            previous=r.get('circles') if r else None
            results.append(None if r is None else [r['u'],r['v']])
        return results
    # 提前初始化共享校正表，避免并行首帧重复建表。
    station_view(frames[0],True,cfg['target'],cfg['camera'])
    with ThreadPoolExecutor(max_workers=workers) as pool:return list(pool.map(one,frames))

def server(root):
    from http.server import HTTPServer,BaseHTTPRequestHandler
    token=(root/'tmp/station-motion-token.txt').read_text().strip()
    cfg=load_held_station(155.2,root/'output/two-camera-calibration-20261029/held_station_manual_motion.json',allow_manual=True)
    folder=root/'output/station-compute-comparison';folder.mkdir(parents=True,exist_ok=True)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def do_POST(self):
            if self.headers.get('Authorization')!='Bearer '+token:self.send_error(403);return
            length=int(self.headers['Content-Length'])
            if length>16000000:self.send_error(400);return
            t=time.monotonic();data=json.loads(self.rfile.read(length));received=time.monotonic()
            blobs=[base64.b64decode(x) for x in data['images']];assert len(blobs)==5
            tag=str(time.time_ns());frames=[]
            for i,blob in enumerate(blobs):
                (folder/(tag+'-%d.jpg'%i)).write_bytes(blob)
                frame=cv2.imdecode(np.frombuffer(blob,np.uint8),1);assert frame.shape==(1080,1920,3);frames.append(frame)
            decoded=time.monotonic();workers=int(data['workers']);assert workers in (1,2,5)
            cv2.setNumThreads(4 if workers==1 else 1)
            result=calculate(frames,cfg,workers);done=time.monotonic()
            reply=json.dumps(dict(centers=result,upload_ms=(received-t)*1000,decode_save_ms=(decoded-received)*1000,compute_ms=(done-decoded)*1000)).encode()
            self.send_response(200);self.send_header('Content-Length',str(len(reply)));self.end_headers();self.wfile.write(reply)
    print('BENCH_READY',flush=True);HTTPServer(('192.168.137.1',18981),Handler).serve_forever()

def client():
    import http.client
    from vision_capture import Cameras
    cfg=load_held_station(155.2,'held_station_manual_motion.json',allow_manual=True)
    # 使用现有worker凭据，不打印凭据。
    env=dict(line.split('=',1) for line in Path('qr.env').read_text().splitlines() if '=' in line)
    t=time.monotonic()
    if '--replay' in sys.argv:
        # 四张已验证实拍帧加首帧复用，仅用于同输入五帧计算负载对比。
        frames=[cv2.imread('/home/rylantu/vision/motion-station-trial-20261108-022546/latency-frame-%d.png'%i) for i in (0,1,2,3,0)]
        assert all(f is not None for f in frames)
        opened=captured=time.monotonic()
    else:
        c=Cameras()
        try:
            cap=c.ring((1920,1080));opened=time.monotonic();frames=[]
            for i in range(5):
                ok,f=cap.read();assert ok;frames.append(f.copy())
            captured=time.monotonic()
        finally:c.close()
    blobs=[cv2.imencode('.jpg',f,[cv2.IMWRITE_JPEG_QUALITY,95])[1].tobytes() for f in frames]
    encoded=time.monotonic();images=[base64.b64encode(b).decode() for b in blobs]
    frames=[cv2.imdecode(np.frombuffer(b,np.uint8),1) for b in blobs]
    results=dict(open_warmup_ms=(opened-t)*1000,capture_ms=(captured-opened)*1000,encode_release_ms=(encoded-captured)*1000,jpeg_bytes=sum(map(len,blobs)),runs=[])
    for n in range(5 if "--serial-only" in sys.argv else 3):
        if '--pc-only' not in sys.argv:
            cv2.setNumThreads(4);t=time.monotonic();r=calculate(frames,cfg,1)
            results['runs'].append(dict(mode='jetson',ms=(time.monotonic()-t)*1000,centers=r))
        for workers in ((1,) if "--serial-only" in sys.argv else (1,2,5)):
            conn=http.client.HTTPConnection('192.168.137.1',18981,timeout=10)
            t=time.monotonic();body=json.dumps(dict(images=images,workers=workers)).encode()
            conn.request('POST','/',body,{'Authorization':'Bearer '+env['SWUST_WORKER_TOKEN']})
            response=conn.getresponse();assert response.status==200
            result=json.loads(response.read());result.update(mode='pc%d'%workers,ms=(time.monotonic()-t)*1000)
            results['runs'].append(result);conn.close()
    print(json.dumps(results),flush=True)
if __name__=='__main__':
    if '--server' in sys.argv:server(Path(__file__).resolve().parents[1])
    else:client()
