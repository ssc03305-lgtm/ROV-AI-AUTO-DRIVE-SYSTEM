param([ValidateSet('c00','c02','c05')][string]$Case='c05', [ValidateSet(0,2,5)][int]$MaxAICorrection=5)
$ErrorActionPreference='Stop'
Write-Host 'v0.6.3 AI ASSIST: capped world-Y correction, only if online model quality passes.' -ForegroundColor Cyan
Write-Host 'Stop other thruster controllers. Ensure matching server and GUI are running; press Play.'
& conda run --no-capture-output -n gz-env python (Join-Path $PSScriptRoot 'rov_ai_assist_waypoint_v063.py') --mode assist --case $Case --max-surge 56 --vel-gain 60 --current-comp 1 --boost-per-mps 16 --ai-max-force $MaxAICorrection
$code=$LASTEXITCODE
if($code -ne 0){ Write-Warning "AI_ASSIST_EXIT $code; inspect logs"; exit $code }
