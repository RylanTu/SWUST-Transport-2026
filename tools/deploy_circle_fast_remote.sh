#!/usr/bin/env bash
# Install the tested circle optimisation without changing calibration data.
set -euo pipefail
stage="${1:?missing staging directory}"
directory="${2:?missing vision directory}"
files=(SWUST2026.py vision_capture.py vision_protocol.py vision_qr.py vision_targets.py vision_color_maintenance.py recognition.py material_circle_fast.py)
cd "$stage"
for name in "${files[@]}"; do test -f "$name"; done
test -f "$directory/qr_capture.py"
PYTHONPATH="$directory" /usr/bin/python3 -m py_compile "${files[@]}"
backup="$directory/backups/circle-fast-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$backup"
for name in "${files[@]}"; do
  if test -f "$directory/$name"; then
    cp -p "$directory/$name" "$backup/$name"
  else
    touch "$backup/$name.was-absent"
  fi
done
rollback() {
  systemctl stop swust-vision.service || true
  for name in "${files[@]}"; do
    if test -f "$backup/$name"; then
      cp -p "$backup/$name" "$directory/$name"
    elif test -f "$backup/$name.was-absent"; then
      rm -f "$directory/$name"
    fi
  done
  echo "Update failed; old files restored, service stopped. Backup: $backup" >&2
}
systemctl stop swust-vision.service
trap rollback ERR
for name in "${files[@]}"; do
  cp -p "$stage/$name" "$directory/$name.deploy"
  mv -f "$directory/$name.deploy" "$directory/$name"
done
systemctl start swust-vision.service
sleep 4
systemctl is-active --quiet swust-vision.service
trap - ERR
echo "Backup: $backup"
sha256sum "$directory/SWUST2026.py" "$directory/recognition.py" "$directory/material_circle_fast.py"
systemctl show swust-vision.service -p ActiveState -p MainPID -p NRestarts
journalctl -u swust-vision.service -n 18 --no-pager
