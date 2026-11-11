"""Fixed USB socket roles. Keep cameras on these sockets; no video-number fallback."""

# 2026-11-10按三路实拍与UVC格式核对：2.1为960p夹爪，2.4为1080p三圆。
STATION_CAMERA = "/dev/v4l/by-path/platform-70090000.xusb-usb-0:2.4:1.0-video-index0"
QR_CAMERA = "/dev/v4l/by-path/platform-70090000.xusb-usb-0:2.2:1.0-video-index0"
GRIPPER_CAMERA = "/dev/v4l/by-path/platform-70090000.xusb-usb-0:2.1:1.0-video-index0"

# 实机UVC原生尺寸；工作图缩放不改变这些采集尺寸。
CAMERA_SIZES = dict(station=(1920, 1080), qr=(1280, 960), gripper=(1280, 960))

CAMERA_FPS = dict(station=30, qr=30, gripper=120)
