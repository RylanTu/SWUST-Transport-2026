param([string]$KeilPath='D:/Keil5/UV4/UV4.exe')
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
$config=Join-Path $root 'firmware/app/robot_config.h'
$original=[IO.File]::ReadAllBytes($config)
try {
    $text=[Text.Encoding]::UTF8.GetString($original)
    if($text -notmatch '#define NAV_WHEEL_TRACE_ENABLED 0'){throw 'Expected trace disabled in normal profile.'}
    [IO.File]::WriteAllText($config,$text.Replace('#define NAV_WHEEL_TRACE_ENABLED 0','#define NAV_WHEEL_TRACE_ENABLED 1'),[Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
    Copy-Item -LiteralPath (Join-Path $root 'firmware/build/SmartTransport.hex') -Destination (Join-Path $root 'firmware/build/WheelTrace.hex') -Force
} finally {
    [IO.File]::WriteAllBytes($config,$original)
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
}
Write-Output 'WheelTrace.hex: current movement profile with buffered wheel diagnostics; original default restored.'
