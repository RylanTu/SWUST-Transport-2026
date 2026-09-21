$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path $PSScriptRoot -Parent
$mainPath = Join-Path $repoRoot 'firmware/app/main.c'
$originalSource = [IO.File]::ReadAllBytes($mainPath)
$sourceText = [Text.Encoding]::UTF8.GetString($originalSource)
try {
    $debugText = $sourceText -replace '#define VISION_MECHANICAL_CALIBRATION_MODE [01]', '#define VISION_MECHANICAL_CALIBRATION_MODE 0'
    $debugText = $debugText -replace '#define RAW_GRAB_DEBUG_MODE [01]', '#define RAW_GRAB_DEBUG_MODE 1'
    [IO.File]::WriteAllText($mainPath,$debugText,[Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1')
    foreach ($extension in @('hex','axf')) {
        Copy-Item -LiteralPath (Join-Path $repoRoot "firmware/build/SmartTransport.$extension") -Destination (Join-Path $repoRoot "firmware/build/RawGraspDebug.$extension")
    }
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/rebuild.log') -Destination (Join-Path $repoRoot 'firmware/build/raw-grasp-debug.log')
} finally {
    [IO.File]::WriteAllBytes($mainPath,$originalSource)
}
Write-Output 'Raw grasp debug: firmware/build/RawGraspDebug.hex (not flashed). SmartTransport.hex/axf also contain this debug build.'
