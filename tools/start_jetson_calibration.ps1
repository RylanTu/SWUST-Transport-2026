param(
    [string]$JetsonAddress = '10.198.6.168',
    [string]$JetsonUser = 'rylantu',
    [int]$WebPort = 8888,
    [string]$RemoteDirectory = '/home/rylantu/vision',
    [string]$CredentialPath = (Join-Path $PSScriptRoot 'jetson-login.xml'),
    [string]$JetsonHostKey = 'SHA256:QrX9hNUHK8lTiC0vyb7gGHmqdmTgekFb8tUFDETYEgA'
)

$ErrorActionPreference = 'Stop'

function Test-CalibrationWeb {
    param([string]$Url)
    try {
        $response = Invoke-WebRequest -Uri $Url -UseBasicParsing -TimeoutSec 3
        return $response.StatusCode -eq 200 -and $response.Content.Contains('placement-premerge-v1') -and $response.Content.Contains('href="/placement"')
    } catch {
        return $false
    }
}

function Start-CalibrationWithSavedPassword {
    $plink = Get-Command plink.exe -ErrorAction SilentlyContinue
    $plinkPath = if ($plink) { $plink.Source } else { Join-Path $env:ProgramFiles 'PuTTY\plink.exe' }
    if (-not (Test-Path -LiteralPath $plinkPath)) { throw 'PuTTY plink.exe is not installed.' }
    $credential = Import-Clixml -LiteralPath $CredentialPath
    if ($credential -isnot [Management.Automation.PSCredential] -or $credential.UserName -ne $JetsonUser) {
        throw 'Saved Jetson credential does not match this user.'
    }
    $password = $credential.GetNetworkCredential().Password
    $passwordFile = Join-Path ([IO.Path]::GetTempPath()) ('jetson-calibration-' + [Guid]::NewGuid().ToString('N') + '.pw')
    $process = $null
    try {
        # Restrict the empty file before writing the short-lived password.
        [IO.File]::WriteAllBytes($passwordFile,[byte[]]@())
        $acl = [Security.AccessControl.FileSecurity]::new()
        $acl.SetAccessRuleProtection($true,$false)
        $sid = [Security.Principal.WindowsIdentity]::GetCurrent().User
        $acl.AddAccessRule([Security.AccessControl.FileSystemAccessRule]::new($sid,'FullControl','Allow'))
        Set-Acl -LiteralPath $passwordFile -AclObject $acl
        [IO.File]::WriteAllText($passwordFile,$password + "`n",[Text.UTF8Encoding]::new($false))
        $remoteCommand = "sudo -S -p '' bash '{0}/start_calibration_web.sh' {1}" -f $RemoteDirectory,$WebPort
        $arguments = @('-ssh','-T','-batch','-no-antispoof','-noagent','-noshare',
            '-hostkey',$JetsonHostKey,'-pwfile',$passwordFile,'-l',$JetsonUser,$JetsonAddress,$remoteCommand)
        $info = [Diagnostics.ProcessStartInfo]::new()
        $info.FileName = $plinkPath
        $info.Arguments = ($arguments | ForEach-Object { '"' + $_.Replace('"','\"') + '"' }) -join ' '
        $info.UseShellExecute = $false
        $info.CreateNoWindow = $true
        $info.RedirectStandardInput = $true
        $info.RedirectStandardOutput = $true
        $info.RedirectStandardError = $true
        $process = [Diagnostics.Process]::Start($info)
        $outputTask = $process.StandardOutput.ReadToEndAsync()
        $errorTask = $process.StandardError.ReadToEndAsync()
        # No PTY: sudo reads this input without echoing it to the console.
        $process.StandardInput.WriteLine($password)
        $process.StandardInput.Close()
        if (-not $process.WaitForExit(60000)) {
            $process.Kill()
            throw 'Jetson SSH startup timed out. Check power and network.'
        }
        if ($process.ExitCode -ne 0) { throw ('Jetson startup failed: ' + $errorTask.Result.Trim()) }
        Write-Host $outputTask.Result.Trim()
    } finally {
        if ($process) {
            if (-not $process.HasExited) { $process.Kill() }
            $process.Dispose()
        }
        if (Test-Path -LiteralPath $passwordFile) { Remove-Item -LiteralPath $passwordFile -Force }
        $password = $null
    }
}

try {
    if ($JetsonAddress -notmatch '^[A-Za-z0-9._:-]+$' -or
        $JetsonUser -notmatch '^[a-z_][a-z0-9_-]*$' -or
        $RemoteDirectory -notmatch '^/[A-Za-z0-9_./-]+$' -or
        $WebPort -lt 1 -or $WebPort -gt 65535) {
        throw 'Invalid Jetson address, user, directory or port.'
    }
    $urlAddress = $JetsonAddress
    if ($JetsonAddress.Contains(':')) { $urlAddress = '[' + $JetsonAddress + ']' }
    $webUrl = 'http://{0}:{1}/' -f $urlAddress, $WebPort
    Write-Host ('Calibration page: ' + $webUrl)

    if (-not (Test-CalibrationWeb $webUrl)) {
        Write-Host 'Starting the Jetson calibration web service...'
        Write-Host 'Calibration mode stops formal vision to release the camera and serial port. Opening the page does not move the robot.'
        if (Test-Path -LiteralPath $CredentialPath) {
            Start-CalibrationWithSavedPassword
        } else {
            $ssh = Get-Command ssh.exe -ErrorAction SilentlyContinue
            if (-not $ssh) { throw 'Windows OpenSSH Client is not installed.' }
            Write-Host 'No saved credential. Enter SSH / sudo passwords when requested.'
            $remoteCommand = "sudo bash '{0}/start_calibration_web.sh' {1}" -f $RemoteDirectory, $WebPort
            & $ssh.Source -tt -o ConnectTimeout=5 -o ConnectionAttempts=1 `
                ($JetsonUser + '@' + $JetsonAddress) $remoteCommand
            if ($LASTEXITCODE -ne 0) {
                throw ('SSH startup failed. Check Jetson power, network and address: ' + $JetsonAddress)
            }
        }

        $ready = $false
        for ($attempt = 0; $attempt -lt 10; $attempt++) {
            if (Test-CalibrationWeb $webUrl) { $ready = $true; break }
            Start-Sleep -Milliseconds 500
        }
        if (-not $ready) {
            throw 'The current calibration page did not respond. Deploy the latest vision files, then check swust-calibration-web logs on Jetson.'
        }
    }

    Write-Host 'Calibration web is ready. Opening your default browser.'
    Start-Process $webUrl
    exit 0
} catch {
    Write-Host ('Startup failed: ' + $_.Exception.Message) -ForegroundColor Red
    Write-Host 'Check that the PC and Jetson are connected to the same reachable network.'
    exit 1
}
