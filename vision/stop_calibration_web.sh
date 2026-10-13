#!/usr/bin/env bash
set -euo pipefail
if [[ ${EUID} -ne 0 ]]; then
    echo "请执行 sudo bash stop_calibration_web.sh" >&2
    exit 1
fi
if systemctl is-active --quiet swust-calibration-web.service; then
    systemctl stop swust-calibration-web.service
    echo "标定网页已停止，相机和串口已释放。"
else
    echo "标定网页服务未运行。此脚本仅管理start_calibration_web.sh启动的服务。"
fi
