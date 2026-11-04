@echo off
cd /d "%~dp0.."
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_formal_vision.ps1" -DynamicCalibrationPath "%~dp0..\output\two-camera-calibration-20261029\dynamic_pick_calibration.json" -HeldCalibrationPath "%~dp0..\output\two-camera-calibration-20261029\held_station_calibration.json" %*
pause
