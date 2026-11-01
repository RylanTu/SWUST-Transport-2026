param([switch]$EnableAutostart,[switch]$LocalOnly,
 [string]$CalibrationPath=(Join-Path $PSScriptRoot '../output/two-camera-calibration-20261029/dual_camera_parameters.json'))
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
$python=Join-Path $root 'tmp/vision-env/Scripts/python.exe'
$token=Join-Path $root 'tmp/station-motion-token.txt'
if(!(Test-Path -LiteralPath $CalibrationPath)){throw 'Complete calibration and export parameters first.'}
if(!(Test-Path -LiteralPath $token)){throw 'Missing station-motion-token.txt; deploy matching token first.'}
$hash=(Get-FileHash -LiteralPath $CalibrationPath -Algorithm SHA256).Hash.ToLower()
$headers=@{Authorization=('Bearer '+[IO.File]::ReadAllText($token).Trim())}
if(!(Get-NetTCPConnection -LocalPort 18978 -State Listen -ErrorAction SilentlyContinue)){
 Start-Process -FilePath $python -ArgumentList @(('"'+(Join-Path $root 'vision/station_precision_worker.py')+'"'),'--host','0.0.0.0','--token-file',('"'+$token+'"'),'--calibration',('"'+$CalibrationPath+'"')) -WorkingDirectory $root -WindowStyle Hidden

}
$deadline=[DateTime]::UtcNow.AddSeconds(15)
$health=$null
while([DateTime]::UtcNow -lt $deadline){
 try{$health=Invoke-RestMethod 'http://127.0.0.1:18978/health' -Headers $headers -TimeoutSec 2;break}catch{Start-Sleep -Milliseconds 250}
}
if(!$health){throw 'Vision worker did not become ready within 15 seconds; check calibration and worker logs.'}
if($health.version -ne 'calibrated-worker-v3' -or $health.calibration_sha256 -ne $hash){throw 'Wrong worker version or calibration. Stop the old worker and restart.'}
& $python (Join-Path $root 'tools/prepare_vision_release.py') --calibration $CalibrationPath
if($LASTEXITCODE -ne 0){throw 'Release preparation failed.'}
if(!$LocalOnly){
 & (Join-Path $PSScriptRoot 'start_dual_camera_calibration.ps1') -Mode motion -EnableVisionAutostart:$EnableAutostart -NoBrowser
}
Write-Host 'Validated station worker ready. Static gripper API available after its calibration passes; legacy formal grasp is locked pending physical revalidation.'
