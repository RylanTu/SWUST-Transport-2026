param(
    [string]$JetsonAddress='192.168.137.168',
    [string]$JetsonUser='rylantu',
    [ValidateSet('calibration','motion')][string]$Mode='calibration',
    [PSCredential]$Credential,
    [switch]$DeployAgent,
    [switch]$EnableVisionAutostart,
    [switch]$LocalOnly,
    [switch]$NoBrowser,
    [switch]$Advanced
)
$ErrorActionPreference='Stop'
Write-Host '正在启动视觉标定，请保留本窗口查看进度。'
$repoRoot=Split-Path $PSScriptRoot -Parent
$python=Join-Path $repoRoot 'tmp/vision-env/Scripts/python.exe'
if(!(Test-Path -LiteralPath $python)){throw 'Run with the project Python environment containing OpenCV, NumPy and Paramiko.'}
$tokenPath=Join-Path $repoRoot 'tmp/dual-camera-calibration-token.txt'
if(!(Test-Path -LiteralPath $tokenPath)){
    [IO.File]::WriteAllText($tokenPath,([Guid]::NewGuid().ToString('N')+[Guid]::NewGuid().ToString('N')),[Text.UTF8Encoding]::new($false))
}
$agentReady=$false
if(!$LocalOnly -and (Test-Path -LiteralPath $tokenPath) -and $Mode -eq 'calibration'){
    Write-Host "正在检查 Jetson ${JetsonAddress}:18980 ..."
    try{
        $headers=@{Authorization=('Bearer '+[IO.File]::ReadAllText($tokenPath).Trim())}
        $check=Invoke-RestMethod -Uri "http://${JetsonAddress}:18980/health" -Headers $headers -TimeoutSec 3
        $agentReady=$check.version -eq 'dual-agent-v1'
        if($Advanced -and ($check.capabilities -notcontains 'single-trial-v1' -or $check.baud -ne 115200)){$agentReady=$false}
    }catch{Write-Host 'Jetson标定接口未响应，将通过SSH启动对应服务。' -ForegroundColor Yellow}
}
if($Mode -eq 'motion' -or $DeployAgent -or (!$LocalOnly -and !$agentReady -and $Mode -eq 'calibration')){
    if($LocalOnly){throw 'LocalOnly cannot switch Jetson services.'}
    if(!$Credential){
        # 用户要求一键连接，默认使用已提供的Jetson口令；认证失败仍可交互重输。
        Write-Host "正在使用预设凭据连接 Jetson 用户 $JetsonUser ..."
        $secret=ConvertTo-SecureString 'RGBtxr666' -AsPlainText -Force
        $Credential=[PSCredential]::new($JetsonUser,$secret)
    }
    if(!$Credential){throw 'Jetson login is required to switch the service.'}
    $config=@{password=$Credential.GetNetworkCredential().Password} | ConvertTo-Json -Compress
    $argsList=@((Join-Path $PSScriptRoot 'deploy_dual_camera_calibration.py'),'--host',$JetsonAddress,'--user',$JetsonUser)
    if($Mode -eq 'motion'){$argsList+='--restore';if($EnableVisionAutostart){$argsList+='--autostart'}}
    # 仅认证失败允许重新输入；连接超时或部署错误不能盲目重复执行。
    for($authAttempt=1;$authAttempt -le 3;$authAttempt++){
        $config | & $python @argsList
        $deployExit=$LASTEXITCODE
        $config=$null
        if($deployExit -eq 0){break}
        if($deployExit -ne 3){throw 'Jetson服务启动失败，请查看上方错误。'}
        if($authAttempt -eq 3){throw 'SSH认证连续失败3次，请核对Jetson登录凭据后再启动。'}
        Write-Host "认证失败，请重新输入用户 $JetsonUser 的密码，注意大小写和输入法。" -ForegroundColor Yellow
        $secret=Read-Host 'Jetson密码' -AsSecureString
        $Credential=[PSCredential]::new($JetsonUser,$secret)
        $config=@{password=$Credential.GetNetworkCredential().Password} | ConvertTo-Json -Compress
    }
    Write-Host 'Jetson服务已启动。'
    $agentReady=$Mode -eq 'calibration'
}
if(!$agentReady -and !$DeployAgent -and !$Credential -and $Mode -eq 'calibration'){
    Write-Host 'Jetson未连接或端点尚未启动；先打开本地界面。首次部署请使用 -DeployAgent。'
}
if($Mode -eq 'motion'){Write-Host '纯运动视觉服务已恢复；请烧录DUAL_CAMERA_CALIBRATION_MODE=0的固件。';exit}
# 直接读取TCP表，避免Get-NetTCPConnection的CIM查询阻塞启动。
$listening=[Net.NetworkInformation.IPGlobalProperties]::GetIPGlobalProperties().GetActiveTcpListeners() | Where-Object {$_.Port -eq 8890}
if($listening){
    try { $existing=Invoke-RestMethod -Uri 'http://127.0.0.1:8890/health' -TimeoutSec 3 }
    catch { throw '8890端口已有旧版或其他服务。请关闭旧标定上位机后重新启动，避免新页面调用旧后端。' }
    if($existing.version -ne 'unified-calibration-v1' -or $existing.agent -ne "http://${JetsonAddress}:18980"){
        throw '已运行上位机的版本或Jetson地址不匹配，请关闭旧标定上位机后重启。'
    }
}
if(!$listening){
    $logDir=Join-Path $repoRoot 'output/calibration-launch'
    New-Item -ItemType Directory -Force $logDir | Out-Null
    Start-Process -FilePath $python -ArgumentList @(('"'+(Join-Path $repoRoot 'vision/dual_camera_web.py')+'"'),'--token-file',('"'+$tokenPath+'"'),'--agent',"http://${JetsonAddress}:18980") -WorkingDirectory $repoRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $logDir 'web.stdout.log') -RedirectStandardError (Join-Path $logDir 'web.stderr.log')
    $ready=$false
    for($attempt=0;$attempt -lt 20;$attempt++){
        try { $h=Invoke-RestMethod 'http://127.0.0.1:8890/health' -TimeoutSec 1; $ready=$h.version -eq 'unified-calibration-v1'; if($ready){break} } catch {}
        Start-Sleep -Milliseconds 250
    }
    if(!$ready){throw "本地上位机启动失败，请查看 $logDir/web.stderr.log"}
}
Write-Host '标定页面：http://127.0.0.1:8890；所有动作由页面按钮明确触发。'
if(!$NoBrowser){Start-Process $(if($Advanced){'http://127.0.0.1:8890/advanced'}else{'http://127.0.0.1:8890'})}
