#!/usr/bin/env bash
# Validate staged vision files, back up the running copy, then restart formal vision.
set -euo pipefail

directory="${1:?missing vision directory}"
stage="${2:?missing stage directory}"
cd "$stage"

files=(
  dynamic_pick_service.py dynamic_grasp.py arm_pose_history.py dynamic_inference.py held_station_profile.py
  dot_grasp_mapping.py gripper_local_calibration.py
  SWUST2026.py vision_capture.py vision_protocol.py vision_qr.py vision_targets.py vision_color_maintenance.py recognition.py qr_capture.py material_circle_fast.py raw_color_first.py station_ring.py station_failure_writer.py station_trace.py qr_diagnostics.py
  material_center_calibration.py height_grasp.py mechanical_calibration_client.py
  calibration_web.py calibration_camera.py calibration_motion.py saved_mapping.py
  placement_calibration.py placement_calibration.html placement_calibration_ui.js
  placement_alignment.py threshold_calibration.html start_calibration_web.sh stop_calibration_web.sh
  test_vision_service.py test_premerge_panel.py test_placement_alignment.py test_station_ring.py
  test_material_center_calibration.py test_material_circle_fast.py test_moving_task_scan.py test_qr_capture.py
)
for name in "${files[@]}"; do test -f "$name"; done
/usr/bin/python3 -m py_compile SWUST2026.py vision_capture.py vision_protocol.py vision_qr.py vision_targets.py vision_color_maintenance.py recognition.py calibration_web.py \
  calibration_camera.py calibration_motion.py saved_mapping.py placement_calibration.py placement_alignment.py
/usr/bin/python3 -m unittest -q test_vision_service test_premerge_panel test_placement_alignment \
  test_station_ring test_material_center_calibration test_material_circle_fast test_moving_task_scan test_qr_capture

backup="$directory/backups/formal-vision-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$backup"
for name in "${files[@]}"; do
  if test -f "$directory/$name"; then cp -p "$directory/$name" "$backup/$name"; fi
done
for name in calibration_workflow.json raw_calibration_settings.json color_calibration.json; do
  if test -f "$directory/$name"; then cp -p "$directory/$name" "$backup/$name"; fi
done

installed=0
rollback() {
  if test "$installed" = 1; then
    for name in "${files[@]}"; do
      if test -f "$backup/$name"; then cp -p "$backup/$name" "$directory/$name"; fi
    done
    systemctl restart swust-vision.service || true
    echo "Formal vision rolled back to $backup" >&2
  fi
}
trap rollback ERR
installed=1
for name in "${files[@]}"; do
  cp -p "$stage/$name" "$directory/$name.deploy"
  mv -f "$directory/$name.deploy" "$directory/$name"
done
sed -i 's/\r$//' "$directory/start_calibration_web.sh" "$directory/stop_calibration_web.sh"
chmod +x "$directory/start_calibration_web.sh" "$directory/stop_calibration_web.sh"
systemctl daemon-reload
systemctl restart swust-vision.service
sleep 4
systemctl is-active --quiet swust-vision.service
trap - ERR
echo "Backup: $backup"
echo "Formal vision: $(systemctl is-active swust-vision.service)"
sha256sum "$directory/SWUST2026.py" "$directory/station_ring.py" \
  "$directory/material_center_calibration.py"
