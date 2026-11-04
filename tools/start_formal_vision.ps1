param([Parameter(Mandatory=$true)][string]$DynamicCalibrationPath,
 [Parameter(Mandatory=$true)][string]$HeldCalibrationPath,
 [switch]$LocalOnly,[switch]$EnableAutostart,
 [string]$ReleaseRoot,[string]$TokenPath,
 [string]$WorkerUrl='http://192.168.137.1:18978',
 [string]$JetsonHost='192.168.137.168',[string]$JetsonUser='rylantu')
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
# 正式运行必须使用已完成验收的导出文件；缺失时引导标定，不使用示例参数替代。
foreach($calibrationFile in @($DynamicCalibrationPath,$HeldCalibrationPath)){
 if(!(Test-Path -LiteralPath $calibrationFile -PathType Leaf)){
  Write-Host "尚未完成正式视觉标定，缺少文件：$calibrationFile" -ForegroundColor Yellow
  Write-Host "请先运行：$(Join-Path $PSScriptRoot 'start_motion_calibration.cmd')"
  Write-Host '在统一标定界面完成动态试抓、持料定位并导出正式配置后，再启动正式视觉。'
  exit 2
 }
}
$python=Join-Path $root 'tmp/vision-env/Scripts/python.exe'
$token=if($TokenPath){$TokenPath}else{Join-Path $root 'tmp/station-motion-token.txt'}
if(!$ReleaseRoot){$ReleaseRoot=Join-Path $root 'output/formal-vision-releases'}
if(!(Test-Path -LiteralPath $token)){
 [IO.File]::WriteAllText($token,([Guid]::NewGuid().ToString('N')+[Guid]::NewGuid().ToString('N')),[Text.UTF8Encoding]::new($false))
}
$release=& $python (Join-Path $PSScriptRoot 'formal_vision_release.py') --dynamic $DynamicCalibrationPath --held $HeldCalibrationPath --token $token --worker-url $WorkerUrl --output $ReleaseRoot
if($LASTEXITCODE -ne 0){throw '本地标定或发布包验收未通过'}
$release=$release.Trim()
$manifest=Get-Content -LiteralPath (Join-Path $release 'release.json') -Raw | ConvertFrom-Json
$headers=@{Authorization=('Bearer '+[IO.File]::ReadAllText($token).Trim())}
$workerPort=([uri]$WorkerUrl).Port
$workerArgs=@(('"'+(Join-Path $release 'station_precision_worker.py')+'"'),'--host','0.0.0.0','--port',$workerPort,'--token-file',('"'+$token+'"'),'--dynamic-calibration',('"'+(Join-Path $release 'dynamic_pick_calibration.json')+'"'))
$started=$null
try{
 if(!(Get-NetTCPConnection -LocalPort $workerPort -State Listen -ErrorAction SilentlyContinue)){
  $started=Start-Process -FilePath $python -ArgumentList $workerArgs -WorkingDirectory $release -WindowStyle Hidden -PassThru -RedirectStandardOutput (Join-Path $release 'worker.stdout.log') -RedirectStandardError (Join-Path $release 'worker.stderr.log')
  [IO.File]::WriteAllText((Join-Path $release 'pc-worker.pid'),[string]$started.Id)
 }
 $deadline=[DateTime]::UtcNow.AddSeconds(20);$health=$null
 while([DateTime]::UtcNow -lt $deadline){
  try{$health=Invoke-RestMethod "http://127.0.0.1:$workerPort/health" -Headers $headers -TimeoutSec 2;break}catch{Start-Sleep -Milliseconds 250}
 }
 if(!$health -or $health.version -ne 'calibrated-worker-v3' -or $health.capabilities -notcontains 'dynamic-v2' -or $health.dynamic_calibration_sha256 -ne $manifest.dynamic_digest -or $health.serial_owner -ne $false){throw '电脑端能力或标定摘要不匹配；旧服务未被强制终止'}
 if(!$LocalOnly){
  $credential=Get-Credential -UserName $JetsonUser -Message '部署正式视觉：口令仅用于本次SSH，不写入文件'
  if(!$credential){throw '未提供SSH凭据'}
  $argsList=@((Join-Path $PSScriptRoot 'formal_vision_release.py'),'--deploy',$release,'--host',$JetsonHost,'--user',$credential.UserName)
  if($EnableAutostart){$argsList+='--autostart'}
  $credential.GetNetworkCredential().Password | & $python @argsList
  if($LASTEXITCODE -ne 0){throw 'Jetson部署失败；查看回退结果'}
 }
 Write-Host "正式视觉电脑端已就绪，发布包：$release"
 if($LocalOnly){Write-Host '仅本地运行；未连接Jetson、未访问串口。'}
}catch{
 # Windows虚拟环境的python.exe还会启动实际解释器；只停父进程会残留端口占用。
 if($started -and !$started.HasExited){& taskkill.exe /PID $started.Id /T /F | Out-Null}
 if($started){Remove-Item -LiteralPath (Join-Path $release 'pc-worker.pid') -ErrorAction SilentlyContinue}
 throw
}
