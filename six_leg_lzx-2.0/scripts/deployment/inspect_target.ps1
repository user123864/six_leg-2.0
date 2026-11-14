[CmdletBinding()]
param(
    [string]$HostAddress = '192.168.31.84',
    [string]$UserName = 'robot',
    [string]$ReportPath
)

$ErrorActionPreference = 'Stop'
if ($HostAddress -notmatch '^[A-Za-z0-9][A-Za-z0-9.-]*$' -or
    $UserName -notmatch '^[A-Za-z0-9_][A-Za-z0-9_.-]*$') {
    throw 'HostAddress or UserName contains unsupported characters.'
}
$ssh = Get-Command ssh -ErrorAction Stop
$client = [System.Net.Sockets.TcpClient]::new()
try {
    $connection = $client.ConnectAsync($HostAddress, 22)
    if (-not $connection.Wait(5000) -or -not $client.Connected) {
        throw 'SSH port 22 is unreachable. Check the laboratory network/VPN and target power.'
    }
} finally {
    $client.Dispose()
}

$projectRoot = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
if (-not $ReportPath) {
    $ReportPath = Join-Path $projectRoot ('logs/deployment/target_' + (Get-Date -Format 'yyyyMMdd_HHmmss') + '.txt')
}
$report = [System.IO.Path]::GetFullPath($ReportPath)
New-Item -ItemType Directory -Force -Path (Split-Path $report -Parent) | Out-Null
$scriptText = [System.IO.File]::ReadAllText((Join-Path $PSScriptRoot 'inspect_target.sh')).Replace("`r`n", "`n")
# Base64 carries the fixed read-only script across shells without quoting its contents.
$payload = [Convert]::ToBase64String([System.Text.Encoding]::UTF8.GetBytes($scriptText))
$remoteCommand = "printf '%s' '$payload' | base64 -d | bash"
Write-Host "Read-only inspection: $UserName@$HostAddress"
Write-Host 'SSH may ask for the host fingerprint and password. Passwords are not stored by this script.'
& $ssh.Source -T -o ConnectTimeout=8 -o ConnectionAttempts=1 "$UserName@$HostAddress" $remoteCommand | Tee-Object -FilePath $report
if ($LASTEXITCODE -ne 0) {
    throw "SSH inspection failed (exit $LASTEXITCODE). Partial report: $report"
}
Write-Host "Report saved: $report"
