#!/usr/bin/env bash
# Explicit manual calibration start: stop formal vision to release camera/UART.
set -euo pipefail
if [[ ${EUID} -ne 0 ]]; then
    echo "请执行 sudo bash start_calibration_web.sh [网页端口] [串口路径]" >&2
    exit 1
fi
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
HTTP_PORT="${1:-8888}"
SERIAL_PORT="${2:-/dev/ttyUSB0}"
if [[ ! ${HTTP_PORT} =~ ^[0-9]{1,5}$ ]] || (( 10#${HTTP_PORT} < 1 || 10#${HTTP_PORT} > 65535 )); then
    echo "网页端口必须是1至65535。" >&2
    exit 1
fi
if [[ ${SCRIPT_DIR} == *' '* || ${SERIAL_PORT} != /dev/* ]]; then
    echo "程序目录不能有空格，串口必须位于/dev下。" >&2
    exit 1
fi
for FILE in calibration_web.py calibration_web.html calibration_ui.js fine_calibration.html fine_calibration_ui.js placement_calibration.py placement_calibration.html placement_calibration_ui.js station_ring.py material_center_calibration.py calibration_workflow.py height_grasp.py fiducial_calibration.py plane_calibration.py navigation_ui.js navigation_calibration.py recognition.py mechanical_calibration_client.py; do
    if [[ ! -f ${SCRIPT_DIR}/${FILE} ]]; then
        echo "缺少文件：${SCRIPT_DIR}/${FILE}" >&2
        exit 1
    fi
done
/usr/bin/python3 -c 'import cv2, numpy, serial'
if systemctl is-active --quiet swust-vision.service; then
    systemctl stop swust-vision.service
    echo "已停止正式视觉服务，摄像头和串口交给标定网页。"
fi
if systemctl is-active --quiet swust-calibration-web.service; then
    echo "标定网页已经运行。查看：sudo systemctl status swust-calibration-web"
    exit 0
fi
# A paused swust-vision process may still be active but has released UART.
# Do not stop it here: route/QR operation needs the formal vision service.
SERVICE_HOME="$(getent passwd "${SUDO_USER:-root}" | cut -d: -f6)"
systemctl reset-failed swust-calibration-web.service 2>/dev/null || true
systemd-run --unit=swust-calibration-web \
    --property="WorkingDirectory=${SCRIPT_DIR}" \
    --property=Restart=no --property=TimeoutStopSec=40 \
    /usr/bin/env "HOME=${SERVICE_HOME:-/root}" PYTHONUNBUFFERED=1 \
    SWUST_COLOR_CAMERA_MATERIAL=csi:0 \
    "SWUST_COLOR_CONFIG=${SCRIPT_DIR}/color_calibration.json" \
    /usr/bin/python3 "${SCRIPT_DIR}/calibration_web.py" \
    --http-port "${HTTP_PORT}" --serial-port "${SERIAL_PORT}"
echo "已提交启动。浏览器访问：http://Jetson的IP:${HTTP_PORT}"
echo "状态：sudo systemctl status swust-calibration-web"
echo "日志：sudo journalctl -u swust-calibration-web -n 50 --no-pager"
echo "停止：sudo bash ${SCRIPT_DIR}/stop_calibration_web.sh"
