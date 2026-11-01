param(
    [string]$JetsonAddress='192.168.137.168',
    [string]$JetsonUser='rylantu',
    [ValidateSet('calibration','motion')][string]$Mode='calibration',
    [PSCredential]$Credential,
    [switch]$DeployAgent,
    [switch]$EnableVisionAutostart,
    [switch]$LocalOnly,
    [switch]$NoBrowser
)
$ErrorActionPreference='Stop'
$repoRoot=Split-Path $PSScriptRoot -Parent
$python=Join-Path $repoRoot 'tmp/vision-env/Scripts/python.exe'
if(!(Test-Path -LiteralPath $python)){throw 'Run with the project Python environment containing OpenCV, NumPy and Paramiko.'}
$tokenPath=Join-Path $repoRoot 'tmp/dual-camera-calibration-token.txt'
if(!(Test-Path -LiteralPath $tokenPath)){
    [IO.File]::WriteAllText($tokenPath,([Guid]::NewGuid().ToString('N')+[Guid]::NewGuid().ToString('N')),[Text.UTF8Encoding]::new($false))
}
$agentReady=$false
if(!$LocalOnly -and (Test-Path -LiteralPath $tokenPath) -and $Mode -eq 'calibration'){
    try{
        $headers=@{Authorization=('Bearer '+[IO.File]::ReadAllText($tokenPath).Trim())}
        $check=Invoke-RestMethod -Uri "http://${JetsonAddress}:18980/health" -Headers $headers -TimeoutSec 3
        $agentReady=$check.version -eq 'dual-agent-v1'
    }catch{}
}
if($Mode -eq 'motion' -or $DeployAgent -or (!$agentReady -and $Credential)){
    if($LocalOnly){throw 'LocalOnly cannot switch Jetson services.'}
    if(!$Credential){$Credential=Get-Credential -UserName $JetsonUser -Message '连接Jetson以切换标定/纯运动视觉服务；不发送运动指令'}
    if(!$Credential){throw 'Jetson login is required to switch the service.'}
    $config=@{password=$Credential.GetNetworkCredential().Password} | ConvertTo-Json -Compress
    $argsList=@((Join-Path $PSScriptRoot 'deploy_dual_camera_calibration.py'),'--host',$JetsonAddress,'--user',$JetsonUser)
    if($Mode -eq 'motion'){$argsList+='--restore';if($EnableVisionAutostart){$argsList+='--autostart'}}
    $config | & $python @argsList
    if($LASTEXITCODE -ne 0){throw 'Jetson service setup failed.'}
}
if(!$agentReady -and !$DeployAgent -and !$Credential -and $Mode -eq 'calibration'){
    Write-Host 'Jetson未连接或端点尚未启动；先打开本地界面。首次部署请使用 -DeployAgent。'
}
if($Mode -eq 'motion'){Write-Host '纯运动视觉服务已恢复；请烧录DUAL_CAMERA_CALIBRATION_MODE=0的固件。';exit}
$listening=Get-NetTCPConnection -LocalPort 8890 -State Listen -ErrorAction SilentlyContinue
if(!$listening){
    Start-Process -FilePath $python -ArgumentList @((Join-Path $repoRoot 'vision/dual_camera_web.py'),'--token-file',$tokenPath,'--agent',"http://${JetsonAddress}:18980") -WorkingDirectory $repoRoot -WindowStyle Hidden
}
Write-Host '标定页面：http://127.0.0.1:8890；所有动作由页面按钮明确触发。'
if(!$NoBrowser){Start-Process 'http://127.0.0.1:8890'}
