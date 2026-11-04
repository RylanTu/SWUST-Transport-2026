# 固定提交的MIT解析工具；所有HMI测试读取已有文件，不烧录屏幕。
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
$folder=Join-Path $root 'tmp/tjc-usart-hmi-toolchain'
$revision='7aa9fb690a5de024b6caaabd44d0a1db1d649001'
if(!(Test-Path -LiteralPath $folder)){
 git clone --no-checkout https://github.com/YXerer668/tjc-usart-hmi-toolchain.git $folder
 if($LASTEXITCODE -ne 0){throw 'HMI测试依赖下载失败'}
 git -C $folder checkout --detach $revision
 if($LASTEXITCODE -ne 0){throw 'HMI测试依赖版本检出失败'}
}
$current=git -C $folder rev-parse HEAD
if($current.Trim() -ne $revision){throw '现有HMI工具版本不同，请单独处理；未覆盖工作目录'}
Write-Host "HMI测试依赖就绪：$revision"
