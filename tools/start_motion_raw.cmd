@echo off
cd /d "%~dp0.."
echo Starting passive motion recorder. No motion commands will be sent.
"tmp\vision-env\Scripts\python.exe" -X utf8 "tools\start_motion_raw.py" %*
if errorlevel 1 echo Recorder startup failed. See the error above.
pause
