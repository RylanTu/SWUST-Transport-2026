"""只读三圆传输实测；不访问运动串口，不修改正式服务。"""
import sys,time,json,base64,struct,http.client,random
from pathlib import Path
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'vision'))
from compare_station_compute import calculate
from held_station_profile import load_held_station

def pack(blobs):
 return b''.join(struct.pack('!I',len(b))+b for b in blobs)
def unpack(body):
 out=[];offset=0
 for _ in range(5):
  n=struct.unpack_from('!I',body,offset)[0];offset+=4;out.append(body[offset:offset+n]);offset+=n
 assert offset==len(body)
 return out

def server():
 from http.server import HTTPServer,BaseHTTPRequestHandler
 root=Path(__file__).resolve().parents[1];token=(root/'tmp/station-motion-token.txt').read_text().strip()
 cfg=load_held_station(155.2,root/'output/two-camera-calibration-20261029/held_station_manual_motion.json',allow_manual=True)
 folder=root/'output/station-transfer-comparison';folder.mkdir(exist_ok=True)
 class H(BaseHTTPRequestHandler):
  def log_message(self,*a):pass
  def do_POST(self):
   if self.headers.get('Authorization')!='Bearer '+token:self.send_error(403);return
   n=int(self.headers['Content-Length']);assert n<40000000
   t=time.perf_counter();body=self.rfile.read(n);received=time.perf_counter()
   fmt=self.headers['X-Format'];workers=int(self.headers['X-Workers'])
   blobs=[base64.b64decode(b) for b in json.loads(body)] if fmt=='json95' else unpack(body)
   frames=[np.frombuffer(b,np.uint8).reshape(1080,1920,3) if fmt=='raw' else cv2.imdecode(np.frombuffer(b,np.uint8),1) for b in blobs]
   decoded=time.perf_counter()
   tag=str(time.time_ns())
   for i,b in enumerate(blobs):(folder/(tag+'-'+str(i)+('.bgr' if fmt=='raw' else '.png' if fmt=='png' else '.jpg'))).write_bytes(b)
   saved=time.perf_counter();cv2.setNumThreads(4 if workers==1 else 1)
   centers=calculate(frames,cfg,workers);done=time.perf_counter()
   result=dict(upload_ms=(received-t)*1000,decode_ms=(decoded-received)*1000,save_ms=(saved-decoded)*1000,compute_ms=(done-saved)*1000,centers=centers)
   data=json.dumps(result).encode();self.send_response(200);self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data)
 print('READY',flush=True);HTTPServer(('192.168.137.1',18981),H).serve_forever()

def client():
 import gi
 gi.require_version('Gst','1.0');from gi.repository import Gst
 from camera_bindings import STATION_CAMERA
 from qr_capture import configure_positioning_controls
 Gst.init(None);p=Gst.parse_launch('v4l2src name=camera ! image/jpeg,width=1920,height=1080,framerate=30/1 ! appsink name=frames max-buffers=2 drop=false sync=false')
 p.get_by_name('camera').set_property('device',STATION_CAMERA);sink=p.get_by_name('frames')
 def read():
  s=sink.emit('try-pull-sample',3*Gst.SECOND);assert s is not None
  b=s.get_buffer();ok,m=b.map(Gst.MapFlags.READ);assert ok
  try:return bytes(m.data),int(b.pts)
  finally:b.unmap(m)
 start=time.perf_counter();p.set_state(Gst.State.PLAYING)
 try:
  configure_positioning_controls(STATION_CAMERA)
  for _ in range(12):read()
  warm=time.perf_counter();native=[];pts=[]
  for _ in range(5):b,ts=read();native.append(b);pts.append(ts)
  acquired=time.perf_counter()
 finally:p.set_state(Gst.State.NULL)
 frames=[cv2.imdecode(np.frombuffer(b,np.uint8),1) for b in native]
 assert all(f.shape==(1080,1920,3) for f in frames)
 cfg=load_held_station(155.2,'held_station_manual_motion.json',allow_manual=True)
 env=dict(l.split('=',1) for l in Path('qr.env').read_text().splitlines() if '=' in l)
 report=dict(warmup_ms=(warm-start)*1000,capture_ms=(acquired-warm)*1000,pts=pts,runs=[],local=[])
 # 所有方案使用同一组五张独立原生帧，避免场景变化混淆比较。
 for repeat in range(3):
  cv2.setNumThreads(4);t=time.perf_counter();centers=calculate(frames,cfg,1)
  report['local'].append(dict(ms=(time.perf_counter()-t)*1000,centers=centers))
  modes=[(f,w) for f in ('native','jpeg95','jpeg85','json95','png','raw') for w in (1,2,5)]
  random.Random(repeat).shuffle(modes)
  for fmt,workers in modes:
   t=time.perf_counter()
   blobs=native if fmt=='native' else [f.tobytes() for f in frames] if fmt=='raw' else [cv2.imencode('.png' if fmt=='png' else '.jpg',f,[cv2.IMWRITE_PNG_COMPRESSION,1] if fmt=='png' else [cv2.IMWRITE_JPEG_QUALITY,85 if fmt=='jpeg85' else 95])[1].tobytes() for f in frames]
   body=json.dumps([base64.b64encode(b).decode() for b in blobs]).encode() if fmt=='json95' else pack(blobs)
   encoded=time.perf_counter();conn=http.client.HTTPConnection('192.168.137.1',18981,timeout=20)
   conn.request('POST','/',body,{'Authorization':'Bearer '+env['SWUST_WORKER_TOKEN'],'X-Format':fmt,'X-Workers':str(workers)})
   response=conn.getresponse();assert response.status==200;result=json.loads(response.read());done=time.perf_counter();conn.close()
   result.update(format=fmt,workers=workers,repeat=repeat,bytes=len(body),encode_pack_ms=(encoded-t)*1000,roundtrip_ms=(done-encoded)*1000,total_ms=(done-t)*1000)
   report['runs'].append(result);print('PROGRESS',repeat,fmt,workers,round(result['total_ms']),sum(x is not None for x in result['centers']),flush=True)
 Path('station-transfer-result.json').write_text(json.dumps(report));print('COMPLETE',flush=True)
if __name__=='__main__':server() if '--server' in sys.argv else client()
