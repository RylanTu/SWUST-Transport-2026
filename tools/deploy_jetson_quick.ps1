param([switch]$CheckOnly)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path $PSScriptRoot -Parent
$python = Join-Path $repoRoot 'tmp/vision-env/Scripts/python.exe'
$entry = Join-Path $PSScriptRoot 'deploy_raw_pick_trial.py'

try {
    if ($PSVersionTable.PSVersion.Major -lt 7) {
        throw '需要 PowerShell 7 或更新版本。'
    }
    foreach ($path in @($python, $entry)) {
        if (!(Test-Path -LiteralPath $path -PathType Leaf)) {
            throw "缺少部署文件：$path"
        }
    }
    Push-Location -LiteralPath $repoRoot
    try {
        $env:PYTHONUTF8 = '1'
        $env:PYTHONIOENCODING = 'utf-8'
        & $python -c 'import paramiko, cv2, numpy; import sys; sys.path[:0] = ["tools", "vision"]; import deploy_raw_pick_trial'
        if ($LASTEXITCODE -ne 0) {
            throw '部署依赖检查失败，请查看上方错误。'
        }
        if ($CheckOnly) {
            Write-Host '部署入口与依赖检查通过。'
            exit 0
        }
        Write-Host '即将更新 Jetson 视觉程序和配置，并重启视觉服务。' -ForegroundColor Cyan
        Write-Host '请在本轮任务结束、车辆停止后部署。'
        $logFolder = Join-Path $repoRoot 'output/jetson-quick-deploy'
        New-Item -ItemType Directory -Path $logFolder -Force | Out-Null
        $logPath = Join-Path $logFolder ((Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.log')
        Write-Host "部署中，日志保存到 $logPath"
        & $python -u $entry 2>&1 | Tee-Object -FilePath $logPath
        if ($LASTEXITCODE -ne 0) {
            throw "部署失败，请查看日志：$logPath"
        }
        Write-Host '部署成功，Jetson 与电脑识别服务已就绪。' -ForegroundColor Green
        Write-Host "日志：$logPath"
    } finally {
        Pop-Location
    }
} catch {
    Write-Host $_.Exception.Message -ForegroundColor Red
    exit 1
}
