# v0.6.1.3 - adaptive current thrust feedforward and yaw-aware output cap
param(
 [ValidateSet('c00','c02','c05')][string]$Case='c05',
 [ValidateSet(48,52,56)][int]$MaxSurge=56,
 [ValidateSet(40,60)][int]$VelGain=60,
 [ValidateSet(0,0.5,1)][double]$CurrentComp=1,
 [ValidateSet(0,8,16)][int]$BoostPerMps=16
)
$ErrorActionPreference='Stop'
$root=$PSScriptRoot
Write-Host "v0.6.1.3 CASE=$Case; max surge=$MaxSurge N; current compensation=$CurrentComp; boost=$BoostPerMps N/(m/s)" -ForegroundColor Cyan
Write-Host 'Start matching server+GUI, press Play. Never run two thruster controllers together.'
& conda run --no-capture-output -n gz-env python (Join-Path $root 'rov_current_waypoint_v0613.py') --case "$Case" --max-surge "$MaxSurge" --vel-gain "$VelGain" --current-comp "$CurrentComp" --boost-per-mps "$BoostPerMps"
$code=$LASTEXITCODE
if($code -ne 0) {
 Write-Warning "CONTROLLER_EXIT $code; see logs folder for the latest v0613 CSV."
 exit $code
}
