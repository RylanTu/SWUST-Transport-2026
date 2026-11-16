$ErrorActionPreference='Stop'
$projectRoot=Split-Path $PSScriptRoot -Parent
$pythonPath=Join-Path $projectRoot 'tmp/vision-env/Scripts/pythonw.exe'
$standbyPath=Join-Path $PSScriptRoot 'vision_standby.py'
if(!(Test-Path -LiteralPath $pythonPath)){throw 'Missing vision Python environment'}
$commandLine='"'+$pythonPath+'" "'+$standbyPath+'"'
$runKey='HKCU:\Software\Microsoft\Windows\CurrentVersion\Run'
New-ItemProperty -Path $runKey -Name 'SWUSTVisionStandby' -Value $commandLine -PropertyType String -Force | Out-Null
Start-Process -FilePath $pythonPath -ArgumentList ('"'+$standbyPath+'"') -WorkingDirectory $projectRoot -WindowStyle Hidden
Write-Output 'SWUST vision standby registered for current user logon and started.'
