@echo off
cd /d "%~dp0.."
"tmp\vision-env\Scripts\python.exe" "tools\switch_jetson_wifi.py" --ssid Tu --subnet 192.168.31.0/24
pause
