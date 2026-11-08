@echo off
set "PWSH=C:\Users\Rylan\.cache\codex-runtimes\codex-primary-runtime\dependencies\native\powershell\pwsh.exe"
if "%~1"=="" (
  "%PWSH%" -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_vision.ps1" -Mode qr
) else (
  "%PWSH%" -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_vision.ps1" %*
)
pause
