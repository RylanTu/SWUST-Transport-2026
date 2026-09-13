"""Capture labeled material views without moving the robot or opening serial."""
import argparse
import time
import uuid
from pathlib import Path
import re
import cv2
from recognition import crop_roi


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', required=True, help='CYLINDER, FRUSTUM, TRI_PRISM, CUBE, SPHERE, UNKNOWN')
    parser.add_argument('--split', choices=('train', 'val', 'test'), required=True)
    parser.add_argument('--camera', default='/dev/video_xia0')
    parser.add_argument('--roi', type=int, nargs=4, required=True)
    parser.add_argument('--output', type=Path, default=Path('material_dataset'))
    parser.add_argument('--count', type=int, default=30)
    parser.add_argument('--interval', type=float, default=2.0)
    args = parser.parse_args()
    if not re.fullmatch('[A-Z0-9_]{1,15}', args.label) or args.count < 1 or args.interval < 0.2:
        parser.error('Invalid label/count/interval')
    dest = args.output/args.split/args.label
    dest.mkdir(parents=True, exist_ok=True)
    session = time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]
    camera = int(args.camera) if args.camera.isdigit() else args.camera
    cap = cv2.VideoCapture(camera)
    try:
        if not cap.isOpened():
            raise RuntimeError('Camera unavailable')
        next_capture = time.monotonic()+2
        saved = 0
        while saved < args.count:
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError('Frame read failed')
            roi = crop_roi(frame, args.roi)
            if time.monotonic() < next_capture:
                continue  # Keep draining frames rather than collecting buffered old views.
            ok, encoded = cv2.imencode('.png', roi)
            if not ok:
                raise RuntimeError('PNG encoding failed')
            path = dest/('{}-{:04d}.png'.format(session, saved))
            path.write_bytes(encoded.tobytes())
            print(path, flush=True)
            saved += 1
            next_capture = time.monotonic()+args.interval
    finally:
        cap.release()


if __name__ == '__main__':
    main()
