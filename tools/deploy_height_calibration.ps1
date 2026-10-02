param(
    [string]$JetsonAddress = '10.198.6.168',
    [string]$JetsonUser = 'rylantu',
    [string]$RemoteDirectory = '/home/rylantu/vision'
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$files = @(
    'SWUST2026.py','qr_capture.py','material_circle_fast.py','test_material_circle_fast.py','test_qr_capture.py','test_moving_task_scan.py','recognition.py','station_ring.py','material_center_calibration.py','calibration_web.py','calibration_web.html',
    'calibration_ui.js','fine_calibration.html','fine_calibration_ui.js',
    'set_grasp_descent.py',
    'calibration_workflow.py','height_grasp.py','fiducial_calibration.py','plane_calibration.py',
    'navigation_ui.js','navigation_calibration.py','mechanical_calibration_client.py',
    'placement_calibration.py','placement_calibration.html','placement_calibration_ui.js',
    'start_calibration_web.sh','stop_calibration_web.sh',
    'test_fiducial_calibration.py','test_calibration_web.py','test_station_ring.py','test_material_center_calibration.py','test_height_grasp.py',
    'test_manual_fine_grasp_branch.py','test_set_grasp_descent.py','test_high_resolution.py'
)
$localFiles = $files | ForEach-Object { Join-Path $root ('vision/' + $_) }
$kit = Join-Path $root 'output/pdf/fiducial_calibration_kit.pdf'
$remoteScript = Join-Path $PSScriptRoot 'deploy_height_calibration_remote.sh'
foreach ($path in $localFiles) {
    if (-not (Test-Path -LiteralPath $path)) { throw "Missing deployment file: $path" }
}
if (-not (Test-Path -LiteralPath $kit)) { throw "Missing calibration kit: $kit" }
if (-not (Test-Path -LiteralPath $remoteScript)) { throw "Missing deployment script: $remoteScript" }
$target = $JetsonUser + '@' + $JetsonAddress
$stage = $RemoteDirectory + '/.height-calibration-deploy'
Write-Host '1/3 Uploading files to a staging directory...'
& ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new $target "rm -rf '$stage' && mkdir -p '$stage'"
if ($LASTEXITCODE -ne 0) { throw 'Could not create the remote staging directory.' }
& scp -o ConnectTimeout=10 @localFiles ($target + ':' + $stage + '/')
if ($LASTEXITCODE -ne 0) { throw 'File upload failed.' }
& scp -o ConnectTimeout=10 $kit ($target + ':' + $stage + '/calibration_kit.pdf')
if ($LASTEXITCODE -ne 0) { throw 'Calibration kit upload failed.' }
& scp -o ConnectTimeout=10 $remoteScript ($target + ':' + $stage + '/deploy_height_calibration_remote.sh')
if ($LASTEXITCODE -ne 0) { throw 'Remote deployment script upload failed.' }

Write-Host '2/3 Backing up and validating on Jetson...'
& ssh -tt -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new $target `
    "bash '$stage/deploy_height_calibration_remote.sh' '$RemoteDirectory' '$stage'"
if ($LASTEXITCODE -ne 0) { throw 'Remote validation or web startup failed. Existing files are in the reported backup directory.' }
Write-Host "Deployment complete: http://${JetsonAddress}:8888/" -ForegroundColor Green
