#!/usr/bin/env bash
export SWUST_COLOR_CONFIG=/home/rylantu/vision/color_calibration.json
exec /usr/bin/python3 /home/rylantu/vision/visual_debug.py --camera-type csi --csi-sensor-id 0 --camera 0 --other-camera /dev/video1 --mode color "$@"
