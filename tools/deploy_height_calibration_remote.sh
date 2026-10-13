#!/usr/bin/env bash
set -euo pipefail

remote_directory="${1:?missing deployment directory}"
stage="${2:?missing staging directory}"
cd "$stage"

/usr/bin/python3 -m py_compile SWUST2026.py vision_capture.py vision_protocol.py vision_qr.py vision_targets.py vision_color_maintenance.py qr_capture.py material_circle_fast.py recognition.py station_ring.py station_failure_writer.py station_trace.py qr_diagnostics.py material_center_calibration.py calibration_web.py placement_calibration.py calibration_camera.py calibration_motion.py saved_mapping.py placement_alignment.py height_grasp.py mechanical_calibration_client.py
/usr/bin/python3 -m unittest test_vision_service test_premerge_panel test_placement_alignment test_station_ring test_material_center_calibration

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
/usr/bin/python3 . 45
echo "Backup: $remote_directory/$backup"
sudo systemctl stop swust-vision.service
sudo systemctl stop swust-calibration-web.service 2>/dev/null || true
sudo bash start_calibration_web.sh 8888 /dev/ttyUSB0
sleep 2
sudo systemctl --no-pager --full status swust-calibration-web.service | sed -n '1,12p'
