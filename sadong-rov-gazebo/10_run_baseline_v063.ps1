param([ValidateSet('c00','c02','c05')][string]$Case='c05')
$ErrorActionPreference='Stop'
Write-Host 'v0.6.3 BASELINE: PID + current compensation, no AI motor correction.' -ForegroundColor Cyan
Write-Host 'Ensure matching server and GUI are running and Play is pressed. Never run two controllers.'
& conda run --no-capture-output -n gz-env python (Join-Path $PSScriptRoot 'rov_ai_assist_waypoint_v063.py') --mode baseline --case $Case --max-surge 56 --vel-gain 60 --current-comp 1 --boost-per-mps 16
$code=$LASTEXITCODE
if($code -ne 0){ Write-Warning "BASELINE_EXIT $code; inspect logs"; exit $code }
