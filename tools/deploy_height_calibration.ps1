param(
    [string]$JetsonAddress = '10.198.6.168',
    [string]$JetsonUser = 'rylantu',
    [string]$RemoteDirectory = '/home/rylantu/vision'
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$files = @(
    'SWUST2026.py','recognition.py','calibration_web.py','calibration_web.html',
    'calibration_ui.js','calibration_workflow.py','height_grasp.py','fiducial_calibration.py','plane_calibration.py',
    'navigation_ui.js','navigation_calibration.py','mechanical_calibration_client.py',
    'start_calibration_web.sh','stop_calibration_web.sh',
    'test_fiducial_calibration.py','test_calibration_web.py'
)
$localFiles = $files | ForEach-Object { Join-Path $root ('vision/' + $_) }
$kit = Join-Path $root 'output/pdf/fiducial_calibration_kit.pdf'
foreach ($path in $localFiles) {
    if (-not (Test-Path -LiteralPath $path)) { throw "Missing deployment file: $path" }
}
if (-not (Test-Path -LiteralPath $kit)) { throw "Missing calibration kit: $kit" }
$target = $JetsonUser + '@' + $JetsonAddress
$stage = $RemoteDirectory + '/.height-calibration-deploy'
Write-Host '1/3 Uploading files to a staging directory...'
& ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new $target "rm -rf '$stage' && mkdir -p '$stage'"
if ($LASTEXITCODE -ne 0) { throw 'Could not create the remote staging directory.' }
& scp -o ConnectTimeout=10 @localFiles ($target + ':' + $stage + '/')
if ($LASTEXITCODE -ne 0) { throw 'File upload failed.' }
& scp -o ConnectTimeout=10 $kit ($target + ':' + $stage + '/calibration_kit.pdf')
if ($LASTEXITCODE -ne 0) { throw 'Calibration kit upload failed.' }

Write-Host '2/3 Backing up and validating on Jetson...'
$names = (($files + 'calibration_kit.pdf') -join ' ')
$remote = @"
set -e
cd '$RemoteDirectory'
stamp=`$(date +%Y%m%d-%H%M%S)
backup="backups/height-calibration-`$stamp"
mkdir -p "`$backup"
for name in $names; do
  if [ -f "`$name" ]; then cp -p "`$name" "`$backup/`$name"; fi
  mv '$stage'/"`$name" "`$name"
done
rm -rf '$stage'
sed -i 's/\r`$//' start_calibration_web.sh stop_calibration_web.sh
chmod +x start_calibration_web.sh stop_calibration_web.sh
/usr/bin/python3 -m py_compile SWUST2026.py recognition.py calibration_web.py calibration_workflow.py height_grasp.py fiducial_calibration.py plane_calibration.py navigation_calibration.py mechanical_calibration_client.py
/usr/bin/python3 -m unittest -v test_fiducial_calibration.py test_calibration_web.py
echo "Backup: `$RemoteDirectory/`$backup"
echo 'Python syntax check passed.'
echo '3/3 Stopping formal vision and starting calibration web...'
sudo systemctl stop swust-vision.service
sudo systemctl stop swust-calibration-web.service 2>/dev/null || true
sudo bash start_calibration_web.sh 8888 /dev/ttyUSB0
sleep 2
sudo systemctl --no-pager --full status swust-calibration-web.service | sed -n '1,12p'
"@
& ssh -tt -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new $target $remote
if ($LASTEXITCODE -ne 0) { throw 'Remote validation or web startup failed. Existing files are in the reported backup directory.' }
Write-Host "Deployment complete: http://${JetsonAddress}:8888/" -ForegroundColor Green
