[CmdletBinding()]
param([switch]$Setup)

$ErrorActionPreference = 'Stop'
$environment = Join-Path $PSScriptRoot '.venv-platform'
$platformPython = Join-Path $environment 'Scripts/python.exe'
if ($Setup) {
    if (-not (Test-Path -LiteralPath $platformPython)) {
        & python -m venv $environment
        if ($LASTEXITCODE -ne 0) { throw 'Failed to create the desktop environment.' }
    }
    & $platformPython -m pip install -r (Join-Path $PSScriptRoot 'tools/desktop/requirements.txt')
    if ($LASTEXITCODE -ne 0) { throw 'Failed to install the desktop dependencies.' }
}
if (-not (Test-Path -LiteralPath $platformPython)) {
    throw 'Run .\platform.ps1 -Setup once to install the desktop environment.'
}
& $platformPython -B (Join-Path $PSScriptRoot 'tools/desktop/hexapod_gui.py')
if ($LASTEXITCODE -ne 0) { throw "Desktop interface exited with code $LASTEXITCODE." }
