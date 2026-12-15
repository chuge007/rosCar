# Start the robot-side host service.
# Scheduled task PA1664RobotHostRun points at this file. The process must be
# detached from the ssh session; a plain "start" is reaped when the session
# closes.
# Live install lives in %LOCALAPPDATA%\Programs\PA1664RobotHost\app; an app
# folder next to this script is only a portable-deployment fallback.
# Keep this file ASCII-only: PowerShell 5.1 reads BOM-less files as ANSI and
# misparses multi-byte comments.
$ErrorActionPreference = 'Stop'
$log = Join-Path $PSScriptRoot 'StartRobotHost.log'
function Write-Log([string]$text) {
    "$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') $text" | Out-File -LiteralPath $log -Append -Encoding utf8
}
try {
    $candidates = @(
        (Join-Path $env:LOCALAPPDATA 'Programs\PA1664RobotHost\app\PA1664RobotHost.exe'),
        (Join-Path $PSScriptRoot 'app\PA1664RobotHost.exe')
    )
    $exe = $candidates | Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
    if (-not $exe) {
        Write-Log ("not found: " + ($candidates -join '; '))
        exit 1
    }
    if (Get-Process -Name 'PA1664RobotHost' -ErrorAction SilentlyContinue) {
        Write-Log 'already running, skip'
        exit 0
    }
    $appDir = Split-Path -Parent $exe
    Start-Process -FilePath $exe -WorkingDirectory $appDir -WindowStyle Hidden
    Write-Log ('started ' + $exe)
} catch {
    Write-Log ('failed: ' + $_.Exception.Message)
    exit 1
}
