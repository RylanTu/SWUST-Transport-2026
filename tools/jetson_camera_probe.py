"""Read-only camera inventory and bounded preview helper (Jetson Python 3.6)."""
import argparse
import base64
import glob
import json
import os
import subprocess
import sys


def inventory():
    rows = []
    seen = set()
    paths = sorted(glob.glob('/dev/v4l/by-path/*-video-index0'))
    for item in sorted(glob.glob('/sys/class/video4linux/video*')):
        try:
            if open(item + '/index').read().strip() == '0':
                paths.append('/dev/' + os.path.basename(item))
        except OSError:
            pass
    for path in paths:
        device = os.path.realpath(path)
        if device in seen:
            continue
        seen.add(device)
        rows.append(dict(path=path, device=device))
    return rows


def diagnostics():
    def run(args):
        try:
            result = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=3)
            return dict(code=result.returncode, text=result.stdout.decode('utf8','replace').strip(),
                        error=result.stderr.decode('utf8','replace').strip())
        except (OSError, subprocess.TimeoutExpired) as exc:
            return dict(code=-1, text='', error=str(exc))
    rows = inventory()
    for row in rows:
        occupied = run(['fuser', '-s', row['device']])
        row['busy'] = True if occupied['code'] == 0 else False if occupied['code'] == 1 else None
    wifi = {}
    for path in glob.glob('/sys/class/net/*/wireless'):
        device = os.path.basename(os.path.dirname(path))
        wifi[device] = run(['iw', 'dev', device, 'get', 'power_save'])
    return dict(ok=True, cameras=rows, serial_devices=sorted(glob.glob('/dev/ttyUSB*')+glob.glob('/dev/ttyACM*')),
                service=run(['systemctl','show','swust-raw-pick-trial','-p','ActiveState','-p','SubState',
                             '-p','WorkingDirectory','-p','NRestarts']), wifi=wifi)


def preview(path):
    # Only paths discovered on this machine may be opened; never accept an arbitrary file.
    if path not in [r['path'] for r in inventory()]:
        raise ValueError('相机已拔出或路径已变化，请重新扫描')
    try:
        busy = subprocess.run(['fuser', '-s', os.path.realpath(path)], timeout=2).returncode == 0
    except FileNotFoundError:
        raise RuntimeError('缺少 fuser，无法检查设备占用；未打开相机')
    if busy:
        raise RuntimeError('相机正在使用中；请在车辆停止后暂停正式视觉，再刷新预览')
    # Camera drivers can block in open/read: isolate them in a process with a hard timeout.
    worker = r'''
import cv2,sys,base64,json,time
cv2.setNumThreads(1)
started=time.monotonic()
c=cv2.VideoCapture(sys.argv[1],cv2.CAP_V4L2)
try:
 if not c.isOpened(): raise RuntimeError('无法打开相机')
 c.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
 c.set(cv2.CAP_PROP_FRAME_WIDTH,640);c.set(cv2.CAP_PROP_FRAME_HEIGHT,480)
 c.set(cv2.CAP_PROP_FPS,30);c.set(cv2.CAP_PROP_BUFFERSIZE,1)
 for _ in range(3):
  ok,frame=c.read()
  if not ok or frame is None: raise RuntimeError('没有收到图像')
 height,width=frame.shape[:2]
 ratio=min(1.,640./width,480./height)
 if ratio<1: frame=cv2.resize(frame,(round(width*ratio),round(height*ratio)))
 ok,jpeg=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,72])
 if not ok: raise RuntimeError('JPEG编码失败')
 print(json.dumps(dict(ok=True,jpeg=base64.b64encode(jpeg.tobytes()).decode('ascii'),width=width,height=height,ms=round((time.monotonic()-started)*1000))))
finally:c.release()
'''
    result = subprocess.run([sys.executable, '-c', worker, path], stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, timeout=8)
    if result.returncode:
        error = result.stderr.decode('utf8', 'replace').strip().splitlines()
        raise RuntimeError(error[-1] if error else '采图失败')
    # Some camera backends print diagnostics to stdout; the final line is our JSON.
    return json.loads(result.stdout.decode('utf8').strip().splitlines()[-1])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--preview')
    parser.add_argument('--status', action='store_true')
    args = parser.parse_args()
    try:
        value = preview(args.preview) if args.preview else diagnostics() if args.status else dict(ok=True, cameras=inventory())
    except subprocess.TimeoutExpired:
        value = dict(ok=False, error='采图超过8秒，已停止本次采集；请检查USB连接或设备占用')
    except Exception as exc:
        value = dict(ok=False, error=str(exc))
    print(json.dumps(value, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
