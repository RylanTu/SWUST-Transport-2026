#!/usr/bin/env bash
set -euo pipefail

SERVICE_NAME="swust-vision.service"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
VISION_SCRIPT="${SCRIPT_DIR}/SWUST2026.py"
PYTHON_BIN="${1:-/usr/bin/python3}"

if [[ ${EUID} -ne 0 ]]; then
    echo "请使用 sudo bash install_jetson_autostart.sh [Python路径]" >&2
    exit 1
fi
if [[ ! -f "${VISION_SCRIPT}" ]]; then
    echo "找不到视觉脚本: ${VISION_SCRIPT}" >&2
    exit 1
fi
if [[ ! -x "${PYTHON_BIN}" ]]; then
    echo "Python不可执行: ${PYTHON_BIN}" >&2
    exit 1
fi
if [[ "${PYTHON_BIN}" != /* ]]; then
    echo "请传入Python的绝对路径，例如 /usr/bin/python3。" >&2
    exit 1
fi
if [[ "${SCRIPT_DIR}" == *" "* || "${PYTHON_BIN}" == *" "* ]]; then
    echo "为兼容Jetson自带的旧版systemd，请将程序放到不含空格的路径。" >&2
    exit 1
fi

SERVICE_PATH="/etc/systemd/system/${SERVICE_NAME}"
SERVICE_HOME="$(getent passwd "${SUDO_USER:-root}" | cut -d: -f6)"
SERVICE_HOME="${SERVICE_HOME:-/root}"
TMP_SERVICE="$(mktemp)"
trap 'rm -f "${TMP_SERVICE}"' EXIT

cat >"${TMP_SERVICE}" <<EOF
[Unit]
Description=SWUST smart transport vision
After=multi-user.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=root
Group=root
WorkingDirectory=${SCRIPT_DIR}
Environment=PYTHONUNBUFFERED=1
Environment=HOME=${SERVICE_HOME}
# 可选部署配置：动态抓取与主控配套设置SWUST_VISION_BAUD=115200。
EnvironmentFile=-${SCRIPT_DIR}/vision-runtime.env
ExecStart=${PYTHON_BIN} -u ${VISION_SCRIPT}
Restart=always
RestartSec=2
TimeoutStopSec=5

[Install]
WantedBy=multi-user.target
EOF

install -m 0644 "${TMP_SERVICE}" "${SERVICE_PATH}"
systemctl daemon-reload
systemctl enable "${SERVICE_NAME}"
# Restart also starts an inactive service and applies updates to a running one.
systemctl restart "${SERVICE_NAME}"

echo "已安装 ${SERVICE_NAME}，以root权限运行 ${VISION_SCRIPT}"
echo "Python: ${PYTHON_BIN}"
echo "查看状态: systemctl status ${SERVICE_NAME}"
echo "实时日志: journalctl -u ${SERVICE_NAME} -f"
echo "停止自启: sudo systemctl disable --now ${SERVICE_NAME}"
systemctl status "${SERVICE_NAME}" --no-pager -l || true
