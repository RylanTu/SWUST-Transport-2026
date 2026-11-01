"""Fixed USB socket roles. Keep cameras on these sockets; no video-number fallback."""

STATION_CAMERA = "/dev/v4l/by-path/platform-70090000.xusb-usb-0:2.1:1.0-video-index0"
QR_CAMERA = "/dev/v4l/by-path/platform-70090000.xusb-usb-0:2.2:1.0-video-index0"
GRIPPER_CAMERA = "/dev/v4l/by-path/platform-70090000.xusb-usb-0:2.4:1.0-video-index0"
