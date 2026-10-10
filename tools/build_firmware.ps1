param(
    [string]$KeilPath = 'D:/Keil5/UV4/UV4.exe',
    [string]$ProjectPath
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path $PSScriptRoot -Parent
if (!$ProjectPath) { $ProjectPath = Join-Path $repoRoot 'firmware/keil/SmartTransport.uvprojx' }
$outputDir = Join-Path $repoRoot 'firmware/build'
$logPath = Join-Path $outputDir 'rebuild.log'
if (!(Test-Path -LiteralPath $KeilPath)) {
    throw "Keil executable not found: $KeilPath. Supply -KeilPath."
}
New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
if (Test-Path -LiteralPath $logPath) { Remove-Item -LiteralPath $logPath }
$process = Start-Process -FilePath $KeilPath -ArgumentList @(
    '-r', ('"' + $projectPath + '"'), '-t', 'SmartTransport',
    '-o', ('"' + $logPath + '"')
) -WindowStyle Hidden -PassThru -Wait
if (!(Test-Path -LiteralPath $logPath)) { throw 'Keil did not produce a build log.' }
$log = Get-Content -LiteralPath $logPath -Raw
Write-Output $log
if ($process.ExitCode -gt 1 -or $log -notmatch '0 Error\(s\)') {
    throw "Keil build failed (exit $($process.ExitCode)). See $logPath"
}
Write-Output "Firmware: $(Join-Path $outputDir 'SmartTransport.hex')"
