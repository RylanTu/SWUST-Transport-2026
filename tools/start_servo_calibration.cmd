@echo off
cd /d "%~dp0.."
"C:\Users\Rylan\.cache\codex-runtimes\codex-primary-runtime\dependencies\native\powershell\pwsh.exe" -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_dual_camera_calibration.ps1" -Advanced -DeployAgent
pause
