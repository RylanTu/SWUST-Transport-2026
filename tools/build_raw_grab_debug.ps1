$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path $PSScriptRoot -Parent
$modePath = Join-Path $repoRoot 'firmware/app/start_projection_config.h'
$originalSource = [IO.File]::ReadAllBytes($modePath)
$encoding = [Text.Encoding]::GetEncoding(28591)
$sourceText = $encoding.GetString($originalSource)
# A separate project name avoids blocking on an already-open Keil project.
$debugProject = Join-Path $repoRoot 'firmware/keil/RawGraspDebugBuild.uvprojx'
Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/keil/SmartTransport.uvprojx') -Destination $debugProject
# Keep the competition output intact; a debug build has its own file name.
$outputs = @{}
foreach ($name in @('SmartTransport.hex','SmartTransport.axf','rebuild.log')) {
    $path = Join-Path $repoRoot "firmware/build/$name"
    $outputs[$path] = if (Test-Path -LiteralPath $path) { [IO.File]::ReadAllBytes($path) } else { $null }
}
try {
    if ($sourceText -notmatch '#define RAW_GRAB_DEBUG_MODE [01]') {
        throw 'RAW_GRAB_DEBUG_MODE is missing from start_projection_config.h'
    }
    $debugText = $sourceText -replace '#define VISION_MECHANICAL_CALIBRATION_MODE [01]', '#define VISION_MECHANICAL_CALIBRATION_MODE 0'
    $debugText = $debugText -replace '#define RAW_GRAB_DEBUG_MODE [01]', '#define RAW_GRAB_DEBUG_MODE 1'
    [IO.File]::WriteAllBytes($modePath,$encoding.GetBytes($debugText))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -ProjectPath $debugProject
    foreach ($extension in @('hex','axf')) {
        Copy-Item -LiteralPath (Join-Path $repoRoot "firmware/build/SmartTransport.$extension") -Destination (Join-Path $repoRoot "firmware/build/RawGraspDebug.$extension")
    }
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/rebuild.log') -Destination (Join-Path $repoRoot 'firmware/build/raw-grasp-debug.log')
} finally {
    [IO.File]::WriteAllBytes($modePath,$originalSource)
    foreach ($path in $outputs.Keys) {
        if ($null -ne $outputs[$path]) { [IO.File]::WriteAllBytes($path,$outputs[$path]) }
        elseif (Test-Path -LiteralPath $path) { Remove-Item -LiteralPath $path }
    }
    if (Test-Path -LiteralPath $debugProject) { Remove-Item -LiteralPath $debugProject }
}
Write-Output 'Raw grasp debug: firmware/build/RawGraspDebug.hex (not flashed). Competition mode and SmartTransport outputs restored.'
