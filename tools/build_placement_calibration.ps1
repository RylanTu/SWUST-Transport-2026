param([string]$KeilPath = 'D:/Keil5/UV4/UV4.exe')
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path $PSScriptRoot -Parent
$source = Join-Path $repoRoot 'firmware/app/robot_build_config.h'
$original = [IO.File]::ReadAllBytes($source)
try {
    $text = [Text.Encoding]::UTF8.GetString($original)
    if ($text -notmatch '#define PLACEMENT_CALIBRATION_MODE 0') { throw 'Expected normal firmware mode 0.' }
    [IO.File]::WriteAllText($source, $text.Replace('#define PLACEMENT_CALIBRATION_MODE 0', '#define PLACEMENT_CALIBRATION_MODE 1'), (New-Object Text.UTF8Encoding $false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/SmartTransport.hex') -Destination (Join-Path $repoRoot 'firmware/build/PlacementCalibration.hex') -Force
} finally {
    [IO.File]::WriteAllBytes($source, $original)
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
}
Write-Output "Placement image: $repoRoot/firmware/build/PlacementCalibration.hex"
