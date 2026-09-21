$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path $PSScriptRoot -Parent
$mainPath = Join-Path $repoRoot 'firmware/app/main.c'
$originalSource = [IO.File]::ReadAllBytes($mainPath)
$sourceText = [Text.Encoding]::UTF8.GetString($originalSource)
if ($sourceText -notmatch '#define VISION_MECHANICAL_CALIBRATION_MODE [01]') {
    throw 'Calibration mode definition was not found.'
}
try {
    $testText = $sourceText -replace '#define VISION_MECHANICAL_CALIBRATION_MODE [01]',
                                   '#define VISION_MECHANICAL_CALIBRATION_MODE 1'
    $testText = $testText -replace '#define RAW_GRAB_DEBUG_MODE [01]', '#define RAW_GRAB_DEBUG_MODE 0'
    [IO.File]::WriteAllText($mainPath, $testText, [Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1')
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/SmartTransport.hex') `
              -Destination (Join-Path $repoRoot 'firmware/build/GeometryCalibration.hex')
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/rebuild.log') `
              -Destination (Join-Path $repoRoot 'firmware/build/geometry-calibration.log')
} finally {
    try {
        $productionText = $sourceText -replace '#define VISION_MECHANICAL_CALIBRATION_MODE [01]',
                                               '#define VISION_MECHANICAL_CALIBRATION_MODE 0'
        $productionText = $productionText -replace '#define RAW_GRAB_DEBUG_MODE [01]', '#define RAW_GRAB_DEBUG_MODE 0'
        [IO.File]::WriteAllText($mainPath, $productionText, [Text.UTF8Encoding]::new($false))
        & (Join-Path $PSScriptRoot 'build_firmware.ps1')
    } finally {
        [IO.File]::WriteAllBytes($mainPath, $originalSource)
    }
}
Write-Output 'Calibration firmware: firmware/build/GeometryCalibration.hex (not flashed)'
