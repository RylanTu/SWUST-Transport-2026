"""USB QR exposure controls. No video capture or device access on import."""
import os
import struct

EXPOSURE_AUTO = 0x009A0901
EXPOSURE_ABSOLUTE = 0x009A0902
EXPOSURE_AUTO_PRIORITY = 0x009A0903
GET_CONTROL = 0xC008561B
SET_CONTROL = 0xC008561C
QR_EXPOSURE_UNITS = 40  # V4L2 units are 100 us: 40 = 4 ms = 1/250 second.


def configure_qr_exposure(camera):
    """Apply and verify manual 1/250 s; never start or stop the video stream.

    This applies only to the USB QR device, not the CSI material/ring camera.
    Also disable automatic frame-rate reduction in low light.
    """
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
