param(
    [string]$KeilPath='D:/Keil5/UV4/UV4.exe',
    [ValidateRange(1,4)][int]$Mode=3,
    [ValidateRange(0,16)][int]$Item=0
)
$ErrorActionPreference='Stop'
# 在写配置之前检查组合，避免错误子项目生成空动作固件。
$maxItem=@{1=4;2=4;3=8;4=16}[$Mode]
if($Item -gt $maxItem) { throw "Mode $Mode requires Item 0..$maxItem." }
$root=Split-Path $PSScriptRoot -Parent
$config=Join-Path $root 'firmware/app/robot_config.h'
$original=[IO.File]::ReadAllBytes($config)
try {
    $text=[Text.Encoding]::UTF8.GetString($original)
    if($text -notmatch '(?m)^#define MOTION_CALIBRATION_MODE [0-4]\s*$') {
        throw 'Expected MOTION_CALIBRATION_MODE 0..4.'
    }
    $text=[regex]::Replace($text,'(?m)^#define MOTION_CALIBRATION_MODE [0-4](?=\s*$)',
                          "#define MOTION_CALIBRATION_MODE $Mode")
    if($text -notmatch '(?m)^#define MOTION_CALIBRATION_ITEM \d+\s*$') {
        throw 'Missing MOTION_CALIBRATION_ITEM.'
    }
    $text=[regex]::Replace($text,'(?m)^#define MOTION_CALIBRATION_ITEM \d+(?=\s*$)',
                          "#define MOTION_CALIBRATION_ITEM $Item")
    [IO.File]::WriteAllText($config,$text,[Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
    Copy-Item -LiteralPath (Join-Path $root 'firmware/build/SmartTransport.hex') `
        -Destination (Join-Path $root 'firmware/build/MotionCalibration.hex') -Force
} finally {
    [IO.File]::WriteAllBytes($config,$original)
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
}
Write-Output "MotionCalibration.hex ready (Mode=$Mode, Item=$Item). Original config and default firmware restored; no flashing performed."
