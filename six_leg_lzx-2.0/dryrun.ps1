[CmdletBinding()]
param(
    [Parameter(Position = 0)]
    [ValidateSet('build', 'check', 'start', 'status', 'logs', 'stop')]
    [string]$Operation = 'check',
    [string]$HostAddress = '192.168.31.84',
    [string]$UserName = 'robot',
    [string]$RemoteDirectory = 'hexapod_platform_dryrun/20261108_stage_a',
    [switch]$Preview
)
$ErrorActionPreference = 'Stop'
if ($HostAddress -notmatch '^[A-Za-z0-9][A-Za-z0-9.-]*$' -or
    $UserName -notmatch '^[A-Za-z0-9_][A-Za-z0-9_.-]*$' -or
    $RemoteDirectory -notmatch '^hexapod_platform_dryrun/[A-Za-z0-9_/-]+$' -or
    $RemoteDirectory.Contains('..')) {
    throw 'Unsupported host, username, or dry-run workspace path.'
}
$command = "cd '$RemoteDirectory' && bash scripts/deployment/dryrun.sh '$Operation'"
if ($Preview) {
    Write-Host "SSH target: $UserName@$HostAddress"
    Write-Host $command
    return
}
$ssh = Get-Command ssh -ErrorAction Stop
& $ssh.Source -t -o ConnectTimeout=8 -o ServerAliveInterval=15 -o ServerAliveCountMax=3 "$UserName@$HostAddress" $command
if ($LASTEXITCODE -ne 0) {
    throw "Remote dry-run operation failed (exit $LASTEXITCODE)."
}
