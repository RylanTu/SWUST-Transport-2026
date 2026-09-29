"""Save one JPEG from the calibration web's MJPEG preview stream."""
import argparse
from pathlib import Path
from urllib.request import urlopen


def capture(url, output):
    with urlopen(url.rstrip('/') + '/stream', timeout=8) as stream:
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError('预览流已关闭')
            if line.lower().startswith(b'content-length:'):
                length = int(line.partition(b':')[2].strip())
                while stream.readline().strip():
                    pass
                image = stream.read(length)
                if len(image) != length or not image.startswith(b'\xff\xd8'):
                    raise RuntimeError('收到的预览帧不完整')
                Path(output).write_bytes(image)
                return length


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('url')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    print(capture(args.url, args.output))
