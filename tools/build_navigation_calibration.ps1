$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path $PSScriptRoot -Parent
$mainPath = Join-Path $repoRoot 'firmware/app/main.c'
$originalSource = [IO.File]::ReadAllBytes($mainPath)
$sourceText = [Text.Encoding]::UTF8.GetString($originalSource)
try {
    $testText = $sourceText -replace '#define BASIC_MOTION_ONLY [01]', '#define BASIC_MOTION_ONLY 1'
    $testText = $testText -replace '#define RAW_GRAB_DEBUG_MODE [01]', '#define RAW_GRAB_DEBUG_MODE 0'
    $testText = $testText -replace '#define VISION_MECHANICAL_CALIBRATION_MODE [01]', '#define VISION_MECHANICAL_CALIBRATION_MODE 0'
    $testText = $testText -replace '#define NAV_POINT_CALIBRATION_MODE [01]', '#define NAV_POINT_CALIBRATION_MODE 1'
    [IO.File]::WriteAllText($mainPath,$testText,[Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1')
    foreach ($extension in @('hex','axf')) {
        Copy-Item -LiteralPath (Join-Path $repoRoot "firmware/build/SmartTransport.$extension") -Destination (Join-Path $repoRoot "firmware/build/NavigationCalibration.$extension")
    }
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/rebuild.log') -Destination (Join-Path $repoRoot 'firmware/build/navigation-calibration.log')
} finally {
    [IO.File]::WriteAllBytes($mainPath,$originalSource)
}
Write-Output 'NavigationCalibration.hex not flashed. SmartTransport.hex/axf also contain this calibration build.'
