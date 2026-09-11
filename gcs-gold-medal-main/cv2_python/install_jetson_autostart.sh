#!/usr/bin/env bash
set -euo pipefail

SERVICE_NAME="swust-vision.service"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
VISION_SCRIPT="${SCRIPT_DIR}/SWUST2026.py"
RUN_USER="${SUDO_USER:-${USER}}"
PYTHON_BIN="${1:-$(command -v python3)}"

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
if [[ "${RUN_USER}" == "root" ]]; then
    echo "请从实际运行视觉的普通用户执行sudo，不要直接以root登录安装。" >&2
    exit 1
fi
if [[ "${SCRIPT_DIR}" == *" "* || "${PYTHON_BIN}" == *" "* ]]; then
    echo "为兼容Jetson自带的旧版systemd，请将程序放到不含空格的路径。" >&2
    exit 1
fi

SERVICE_PATH="/etc/systemd/system/${SERVICE_NAME}"
TMP_SERVICE="$(mktemp)"
trap 'rm -f "${TMP_SERVICE}"' EXIT

cat >"${TMP_SERVICE}" <<EOF
[Unit]
Description=SWUST smart transport vision
After=multi-user.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=${RUN_USER}
SupplementaryGroups=video dialout
WorkingDirectory=${SCRIPT_DIR}
Environment=PYTHONUNBUFFERED=1
ExecStart=${PYTHON_BIN} -u ${VISION_SCRIPT}
Restart=always
RestartSec=2
TimeoutStopSec=5

[Install]
WantedBy=multi-user.target
EOF

install -m 0644 "${TMP_SERVICE}" "${SERVICE_PATH}"
systemctl daemon-reload
systemctl enable --now "${SERVICE_NAME}"

echo "已安装并启动 ${SERVICE_NAME}"
echo "查看状态: systemctl status ${SERVICE_NAME}"
echo "实时日志: journalctl -u ${SERVICE_NAME} -f"
echo "停止自启: sudo systemctl disable --now ${SERVICE_NAME}"
