param(
    [string]$JetsonAddress = '10.198.6.168',
    [string]$JetsonUser = 'rylantu',
    [string]$RemoteDirectory = '/home/rylantu/vision'
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$files = @(
    'calibration_web.py',
    'calibration_camera.py',
    'calibration_motion.py',
    'saved_mapping.py',
    'threshold_calibration.html',
    'placement_calibration.py',
    'placement_calibration.html',
    'placement_calibration_ui.js',
    'placement_alignment.py',
    'station_ring.py','station_failure_writer.py','station_trace.py','qr_diagnostics.py',
    'material_center_calibration.py',
    'height_grasp.py',
    'recognition.py',
    'mechanical_calibration_client.py',
    'SWUST2026.py',
    'vision_capture.py',
    'vision_protocol.py',
    'vision_qr.py',
    'vision_targets.py',
    'dynamic_pick_service.py', 'dynamic_grasp.py', 'dynamic_capture_lane.py', 'arm_pose_history.py',
    'dynamic_inference.py', 'held_station_profile.py', 'dot_grasp_mapping.py', 'gripper_local_calibration.py',
    'vision_color_maintenance.py',
    'test_vision_service.py',
    'qr_capture.py',
    'material_circle_fast.py', 'raw_color_first.py',
    'start_calibration_web.sh',
    'stop_calibration_web.sh',
    'source_for_tests.py',
    'test_qr_capture.py',
    'test_moving_task_scan.py',
    'test_premerge_panel.py',
    'test_station_ring.py',
    'test_material_center_calibration.py',
    'test_height_grasp.py',
    'test_placement_alignment.py'
)
$localFiles = $files | ForEach-Object { Join-Path $root ('vision/' + $_) }
$remoteScript = Join-Path $PSScriptRoot 'deploy_height_calibration_remote.sh'
foreach ($path in $localFiles) {
    if (-not (Test-Path -LiteralPath $path)) { throw "Missing deployment file: $path" }
}
if (-not (Test-Path -LiteralPath $remoteScript)) { throw "Missing deployment script: $remoteScript" }
$target = $JetsonUser + '@' + $JetsonAddress
$stage = $RemoteDirectory + '/.height-calibration-deploy'
Write-Host '1/3 Uploading files to a staging directory...'
& ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new $target "rm -rf '$stage' && mkdir -p '$stage'"
if ($LASTEXITCODE -ne 0) { throw 'Could not create the remote staging directory.' }
& scp -o ConnectTimeout=10 @localFiles ($target + ':' + $stage + '/')
if ($LASTEXITCODE -ne 0) { throw 'File upload failed.' }
& scp -o ConnectTimeout=10 $remoteScript ($target + ':' + $stage + '/deploy_height_calibration_remote.sh')
if ($LASTEXITCODE -ne 0) { throw 'Remote deployment script upload failed.' }

Write-Host '2/3 Backing up and validating on Jetson...'
& ssh -tt -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new $target `
    "bash '$stage/deploy_height_calibration_remote.sh' '$RemoteDirectory' '$stage'"
if ($LASTEXITCODE -ne 0) { throw 'Remote validation or web startup failed. Existing files are in the reported backup directory.' }
Write-Host "Deployment complete: http://${JetsonAddress}:8888/" -ForegroundColor Green
