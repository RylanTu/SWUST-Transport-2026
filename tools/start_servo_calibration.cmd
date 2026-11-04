@echo off
cd /d "%~dp0.."
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_dual_camera_calibration.ps1" -Advanced -DeployAgent
pause
