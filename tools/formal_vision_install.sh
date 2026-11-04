#!/usr/bin/env bash
# 独立版本目录；只有健康检查通过才提交。失败恢复原unit及互斥服务状态。
set -euo pipefail
stage="${1:?缺少发布包}"
autostart="${2:-0}"
test "$EUID" = 0
test "$autostart" = 0 || test "$autostart" = 1
cd "$stage"
/usr/bin/python3 -c 'from formal_vision_entry import verify_release; verify_release(".")'
release=$(/usr/bin/python3 -c 'import json; print(json.load(open("release.json"))["release"])')
[[ "$release" =~ ^[0-9a-f]{32}$ ]]
target="/opt/swust-vision/releases/$release"
test ! -e "$target"
mkdir -p "$target"
cp -a "$stage/." "$target/"
chmod 700 "$target"
chmod 600 "$target/worker-token.txt"
unit=/etc/systemd/system/swust-vision.service
backup="$target/rollback"
mkdir "$backup"
services=(swust-vision swust-dual-camera-calibration swust-station-motion-test swust-flow-raw-capture swust-stop-trace-test)
had_unit=0
if test -e "$unit" || test -L "$unit"; then cp -a "$unit" "$backup/unit"; had_unit=1; fi
for s in "${services[@]}"; do
  systemctl is-active "$s" >"$backup/$s.active" || true
  systemctl is-enabled "$s" >"$backup/$s.enabled" || true
done
rollback() {
  trap - ERR INT TERM
  systemctl stop swust-vision || true
  # 原unit可能是符号链接，先移除新文件才能按原类型恢复。
  rm -f "$unit"
  if test "$had_unit" = 1; then cp -a "$backup/unit" "$unit"; fi
  systemctl daemon-reload
  for s in "${services[@]}"; do
    case "$(cat "$backup/$s.enabled")" in
      enabled) systemctl enable "$s" || true ;;
      disabled) systemctl disable "$s" || true ;;
    esac
    if grep -qx active "$backup/$s.active"; then systemctl start "$s" || true; fi
  done
  echo '正式视觉未通过健康检查，已恢复原服务配置与运行状态。' >&2
  exit 1
}
trap rollback ERR INT TERM
for s in "${services[@]}"; do
  # 未安装的服务允许不存在；已安装的服务停止失败必须回退。
  if systemctl cat "$s" >/dev/null 2>&1; then systemctl stop "$s"; fi
done
cat >"$unit" <<EOF
[Unit]
Description=SWUST formal vision $release
After=network-online.target
Wants=network-online.target
Conflicts=swust-dual-camera-calibration.service swust-station-motion-test.service swust-flow-raw-capture.service swust-stop-trace-test.service
[Service]
Type=simple
User=root
WorkingDirectory=$target
Environment=PYTHONUNBUFFERED=1
ExecStart=/usr/bin/python3 -u $target/formal_vision_entry.py
Restart=on-failure
RestartSec=3
TimeoutStopSec=8
[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl start swust-vision
healthy=0
for ((i=0; i<45; i++)); do
  if systemctl is-active --quiet swust-vision && test -f "$target/ready.json"; then healthy=1; break; fi
  sleep 1
done
test "$healthy" = 1
/usr/bin/python3 - "$target" <<'PY'
import json,os,sys
from pathlib import Path
p=Path(sys.argv[1]);m=json.loads((p/'release.json').read_text());r=json.loads((p/'ready.json').read_text())
assert r['release']==m['release'] and r['dynamic_digest']==m['dynamic_digest'] and r['baud']==115200
os.kill(r['pid'],0)
PY
# 持久化时关闭互斥服务自启；只启动一次时保留原自启配置。
if test "$autostart" = 1; then
  for s in "${services[@]:1}"; do
    if systemctl cat "$s" >/dev/null 2>&1; then systemctl disable "$s"; fi
  done
  systemctl enable swust-vision
fi
trap - ERR INT TERM
echo "正式视觉已就绪：$release，串口115200；回退记录：$backup"
