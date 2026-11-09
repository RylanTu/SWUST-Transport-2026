@echo off
chcp 65001 >nul
cd /d "%~dp0.."
echo 选择本次供电方式：
echo 1 原装电源插电   2 充电宝供电   3 内置电池
choice /c 123 /n /m "输入1/2/3："
set "LABEL=ac"
if errorlevel 2 set "LABEL=powerbank"
if errorlevel 3 set "LABEL=battery"
echo 请保持相同电源性能设置、屏幕亮度，关闭其他高负载程序。
echo 切换电源后建议等待60秒再开始。本测试不连接Jetson。
pause
set "PYTHONUTF8=1"
"tmp\vision-env\Scripts\python.exe" tools\benchmark_power_vision.py --label %LABEL%
if errorlevel 1 echo 测试失败，请保留上方错误信息。
pause
