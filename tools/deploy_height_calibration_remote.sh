#!/usr/bin/env bash
set -euo pipefail

remote_directory="${1:?missing deployment directory}"
stage="${2:?missing staging directory}"
cd "$stage"

/usr/bin/python3 -m py_compile SWUST2026.py qr_capture.py material_circle_fast.py recognition.py station_ring.py material_center_calibration.py calibration_web.py placement_calibration.py calibration_workflow.py height_grasp.py fiducial_calibration.py plane_calibration.py navigation_calibration.py mechanical_calibration_client.py set_grasp_descent.py
/usr/bin/python3 -m unittest -q \
  test_material_circle_fast.FastCircleTests.test_subpixel_fit_improves_an_offset_hough_seed \
  test_material_circle_fast.FastCircleTests.test_partial_arc_does_not_change_center \
  test_material_circle_fast.FastCircleTests.test_crop_restores_global_coordinates_and_tracks_small_view \
  test_material_circle_fast.FastCircleTests.test_all_six_colours_use_the_same_global_center \
  test_material_circle_fast.FastCircleTests.test_maps_reused_and_changed_calibration_invalidates
/usr/bin/python3 -m unittest -v test_qr_capture.py test_moving_task_scan.py test_fiducial_calibration.py test_calibration_web.py test_station_ring.py test_material_center_calibration.py test_manual_fine_grasp_branch.py test_set_grasp_descent.py
/usr/bin/python3 -m unittest -v test_height_grasp.HeightGraspTests.test_target_requires_stability_and_requested_color test_height_grasp.HeightGraspTests.test_black_target_enables_black_top_detection test_height_grasp.HeightGraspTests.test_confirmed_circle_bias_changes_only_outgoing_visual_pixel
/usr/bin/python3 -m unittest -v test_high_resolution.HighResolutionTests.test_dark_red_top_on_white_board_is_not_rejected_as_sidewall test_high_resolution.HighResolutionTests.test_dark_red_sidewall_inside_red_surround_is_rejected

cd "$remote_directory"
backup="backups/height-calibration-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$backup"
for source in "$stage"/*; do
    name="${source##*/}"
    if [ "$name" = deploy_height_calibration_remote.sh ]; then continue; fi
    if [ -f "$name" ]; then cp -p "$name" "$backup/$name"; fi
    mv "$source" "$name"
done
for name in raw_calibration_settings.json calibration_workflow.json; do
    if [ -f "$name" ]; then cp -p "$name" "$backup/$name"; fi
done
rm -f "$stage/deploy_height_calibration_remote.sh"
rmdir "$stage"
sed -i 's/\r$//' start_calibration_web.sh stop_calibration_web.sh
chmod +x start_calibration_web.sh stop_calibration_web.sh
/usr/bin/python3 set_grasp_descent.py . 45
echo "Backup: $remote_directory/$backup"
sudo systemctl stop swust-vision.service
sudo systemctl stop swust-calibration-web.service 2>/dev/null || true
sudo bash start_calibration_web.sh 8888 /dev/ttyUSB0
sleep 2
sudo systemctl --no-pager --full status swust-calibration-web.service | sed -n '1,12p'
