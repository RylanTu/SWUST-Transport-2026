#!/usr/bin/env bash
# Validate staged vision files, back up the running copy, then restart formal vision.
set -euo pipefail

directory="${1:?missing vision directory}"
stage="${2:?missing stage directory}"
cd "$stage"

files=(
  SWUST2026.py qr_capture.py material_circle_fast.py test_material_circle_fast.py test_qr_capture.py test_moving_task_scan.py recognition.py station_ring.py material_center_calibration.py
  calibration_web.py calibration_web.html calibration_ui.js
  fine_calibration.html fine_calibration_ui.js
  calibration_workflow.py height_grasp.py fiducial_calibration.py
  plane_calibration.py navigation_ui.js navigation_calibration.py
  mechanical_calibration_client.py set_grasp_descent.py
  start_calibration_web.sh stop_calibration_web.sh
)
for name in "${files[@]}"; do test -f "$name"; done

/usr/bin/python3 -m py_compile SWUST2026.py qr_capture.py material_circle_fast.py recognition.py station_ring.py \
  material_center_calibration.py calibration_web.py calibration_workflow.py \
  height_grasp.py fiducial_calibration.py plane_calibration.py \
  navigation_calibration.py mechanical_calibration_client.py
/usr/bin/python3 -m unittest -q \
  test_material_circle_fast.FastCircleTests.test_subpixel_fit_improves_an_offset_hough_seed \
  test_material_circle_fast.FastCircleTests.test_partial_arc_does_not_change_center \
  test_material_circle_fast.FastCircleTests.test_crop_restores_global_coordinates_and_tracks_small_view \
  test_material_circle_fast.FastCircleTests.test_all_six_colours_use_the_same_global_center \
  test_material_circle_fast.FastCircleTests.test_maps_reused_and_changed_calibration_invalidates
/usr/bin/python3 -m unittest -q test_qr_capture test_moving_task_scan test_fiducial_calibration test_calibration_web \
  test_station_ring test_material_center_calibration test_manual_fine_grasp_branch \
  test_set_grasp_descent
/usr/bin/python3 -m unittest -q \
  test_height_grasp.HeightGraspTests.test_target_requires_stability_and_requested_color \
  test_height_grasp.HeightGraspTests.test_black_target_enables_black_top_detection \
  test_height_grasp.HeightGraspTests.test_confirmed_circle_bias_changes_only_outgoing_visual_pixel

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
