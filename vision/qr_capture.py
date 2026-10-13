"""USB扫码曝光设置，导入模块不开摄像头或设备。"""
import os
import struct

EXPOSURE_AUTO = 0x009A0901
EXPOSURE_ABSOLUTE = 0x009A0902
EXPOSURE_AUTO_PRIORITY = 0x009A0903
GET_CONTROL = 0xC008561B
SET_CONTROL = 0xC008561C
QR_EXPOSURE_UNITS = 40  # V4L2曝光单位100微秒；40表示4ms，即1/250秒。


def configure_qr_exposure(camera):
    """设置并验证USB扫码相机1/250秒曝光，不启动或停止视频；关闭弱光自动降帧，CSI物块摄像头不受影响。"""
    import fcntl
    device = '/dev/video%d' % camera if isinstance(camera, int) else str(camera)
    if not device.startswith('/dev/video'):
        raise ValueError('QR USB REQUIRED')
    fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    try:
        for control, value in ((EXPOSURE_AUTO, 1), (EXPOSURE_AUTO_PRIORITY, 0),
                               (EXPOSURE_ABSOLUTE, QR_EXPOSURE_UNITS)):
            fcntl.ioctl(fd, SET_CONTROL, struct.pack('Ii', control, value))
        values = []
        for control in (EXPOSURE_AUTO, EXPOSURE_ABSOLUTE, EXPOSURE_AUTO_PRIORITY):
            data = bytearray(struct.pack('Ii', control, 0))
            fcntl.ioctl(fd, GET_CONTROL, data, True)
            values.append(struct.unpack('Ii', data)[1])
        if values != [1, QR_EXPOSURE_UNITS, 0]:
            raise ValueError('QR EXPOSURE')
        return dict(device=device, exposure_us=4000, auto_exposure=False,
                    auto_frame_rate=False)
    finally:
        os.close(fd)
