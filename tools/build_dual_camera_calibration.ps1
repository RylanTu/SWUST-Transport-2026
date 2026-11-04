param([string]$KeilPath='D:/Keil5/UV4/UV4.exe')
$ErrorActionPreference='Stop'
$repoRoot=Split-Path $PSScriptRoot -Parent
$source=Join-Path $repoRoot 'firmware/app/robot_config.h'
$original=[IO.File]::ReadAllBytes($source)
try {
    $text=[Text.Encoding]::UTF8.GetString($original)
    if($text -notmatch '#define DUAL_CAMERA_CALIBRATION_MODE 0'){throw 'Expected normal dual-camera mode 0.'}
    # 光流原始采集会把串口切到1M。专用标定镜像必须明确退出该模式，匹配Agent的115200。
    # 这里只生成独立镜像；finally逐字节恢复原配置，不修改任何路线/比例/转向补偿。
    $runtimeBase=$text.Replace('#define FLOW_RAW_CAPTURE_MODE 1','#define FLOW_RAW_CAPTURE_MODE 0').Replace('#define FLOW_RAW_STRAIGHT_TEST 1','#define FLOW_RAW_STRAIGHT_TEST 0').Replace('#define DYNAMIC_GRASP_ENABLED 1','#define DYNAMIC_GRASP_ENABLED 0')
    [IO.File]::WriteAllText($source,$runtimeBase.Replace('#define DUAL_CAMERA_CALIBRATION_MODE 0','#define DUAL_CAMERA_CALIBRATION_MODE 1'),[Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/SmartTransport.hex') -Destination (Join-Path $repoRoot 'firmware/build/DualCameraCalibration.hex') -Force
    $withoutVision=$runtimeBase.Replace('#define BASIC_MOTION_ONLY 0','#define BASIC_MOTION_ONLY 1').Replace('#define NAV_MOTION_STATION_VISION 1','#define NAV_MOTION_STATION_VISION 0')
    [IO.File]::WriteAllText($source,$withoutVision,[Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/SmartTransport.hex') -Destination (Join-Path $repoRoot 'firmware/build/MotionOnlyNoVision.hex') -Force
} finally {
    [IO.File]::WriteAllBytes($source,$original)
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
}
Write-Output "Calibration: $repoRoot/firmware/build/DualCameraCalibration.hex"
Write-Output "Motion without vision: $repoRoot/firmware/build/MotionOnlyNoVision.hex"
Write-Output "Original profile restored: $repoRoot/firmware/build/SmartTransport.hex"
