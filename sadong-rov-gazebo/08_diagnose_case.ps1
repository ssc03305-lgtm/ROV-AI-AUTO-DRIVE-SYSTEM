param([ValidateSet('c00','c02','c05')][string]$Case='c02')
$ErrorActionPreference='Stop'
& conda run --no-capture-output -n gz-env python (Join-Path $PSScriptRoot 'diagnose_waypoint_timeout_v0611.py') --case "$Case"
if($LASTEXITCODE -ne 0){Write-Warning "LOG_DIAG_EXIT $LASTEXITCODE"}
