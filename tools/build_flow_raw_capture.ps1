param([string]$KeilPath='D:/Keil5/UV4/UV4.exe',[switch]$Straight)
$ErrorActionPreference='Stop'
$repoRoot=Split-Path $PSScriptRoot -Parent
$source=Join-Path $repoRoot 'firmware/app/robot_config.h'
$original=[IO.File]::ReadAllBytes($source)
$image=if($Straight){'FlowRawStraight.hex'}else{'FlowRawCapture.hex'}
try {
    $text=[Text.Encoding]::UTF8.GetString($original)
    if($text -notmatch '#define FLOW_RAW_CAPTURE_MODE 0'){throw 'Expected normal dual-camera mode 0.'}
    $text=$text.Replace('#define FLOW_RAW_CAPTURE_MODE 0','#define FLOW_RAW_CAPTURE_MODE 1')
    if($Straight){$text=$text.Replace('#define FLOW_RAW_STRAIGHT_TEST 0','#define FLOW_RAW_STRAIGHT_TEST 1')}
    [IO.File]::WriteAllText($source,$text,[Text.UTF8Encoding]::new($false))
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
    Copy-Item -LiteralPath (Join-Path $repoRoot 'firmware/build/SmartTransport.hex') -Destination (Join-Path $repoRoot "firmware/build/$image") -Force
} finally {
    [IO.File]::WriteAllBytes($source,$original)
    & (Join-Path $PSScriptRoot 'build_firmware.ps1') -KeilPath $KeilPath
}
Write-Output "Raw capture: $repoRoot/firmware/build/$image"
