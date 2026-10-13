@echo off
title Jetson Calibration
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_jetson_calibration.ps1"
if errorlevel 1 pause
