param([string]$KeilPath='D:/Keil5/UV4/UV4.exe')
$ErrorActionPreference='Stop'
$repoRoot=Split-Path $PSScriptRoot -Parent
$source=Join-Path $repoRoot 'firmware/app/robot_config.h'
$original=[IO.File]::ReadAllBytes($source)
try {
    $text=[Text.Encoding]::UTF8.GetString($original)
    if($text -notmatch '#define DUAL_CAMERA_CALIBRATION_MODE 0'){throw 'Expected normal dual-camera mode 0.'}
    [IO.File]::WriteAllText($source,$text.Replace('#define DUAL_CAMERA_CALIBRATION_MODE 0','#define DUAL_CAMERA_CALIBRATION_MODE 1'),[Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/SmartTransport.hex') -Destination (Join-Path $repoRoot 'firmware/build/DualCameraCalibration.hex') -Force
    $withoutVision=$text.Replace('#define NAV_MOTION_STATION_VISION 1','#define NAV_MOTION_STATION_VISION 0')
    [IO.File]::WriteAllText($source,$withoutVision,[Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/SmartTransport.hex') -Destination (Join-Path $repoRoot 'firmware/build/MotionOnlyNoVision.hex') -Force
} finally {
    [IO.File]::WriteAllBytes($source,$original)
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
}
Write-Output "Calibration: $repoRoot/firmware/build/DualCameraCalibration.hex"
Write-Output "Motion without vision: $repoRoot/firmware/build/MotionOnlyNoVision.hex"
Write-Output "Motion-only restored: $repoRoot/firmware/build/SmartTransport.hex"
