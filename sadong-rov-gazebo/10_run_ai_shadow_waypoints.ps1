# v0.6.2 AI Shadow: uses the v0.6.1.3 physics controller unchanged.
param(
 [ValidateSet('c00','c02','c05')][string]$Case='c05',
 [ValidateSet(48,52,56)][int]$MaxSurge=56,
 [ValidateSet(40,60)][int]$VelGain=60,
 [ValidateSet(0,0.5,1)][double]$CurrentComp=1,
 [ValidateSet(0,8,16)][int]$BoostPerMps=16
)
$ErrorActionPreference='Stop'
$root=$PSScriptRoot
Write-Host 'AI SHADOW ONLY: AI predicts current drift but never modifies motor commands.' -ForegroundColor Cyan
Write-Host 'Use original 01_run_case_server.ps1 and 02_run_gui.ps1; Play in GUI.'
& conda run --no-capture-output -n gz-env python (Join-Path $root 'rov_ai_shadow_waypoint_v062.py') --case "$Case" --max-surge "$MaxSurge" --vel-gain "$VelGain" --current-comp "$CurrentComp" --boost-per-mps "$BoostPerMps"
$code=$LASTEXITCODE
if($code -ne 0){ Write-Warning "AI_SHADOW_EXIT $code; inspect logs"; exit $code }
