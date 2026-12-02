param([ValidateSet('c00','c02','c05')][string]$Case='c00')
$ErrorActionPreference='Stop'
$root=$PSScriptRoot
$models=Join-Path $root 'models'
$env:GZ_SIM_RESOURCE_PATH=if($env:GZ_SIM_RESOURCE_PATH){"$models;$env:GZ_SIM_RESOURCE_PATH"}else{$models}
$world=Join-Path $root "worlds\v061_current_$Case.sdf"
if(-not(Test-Path -LiteralPath $world)){throw "MISSING_WORLD $world"}
Write-Host "STARTING Gazebo v0.6.3 AI A/B trial world, CURRENT CASE: $Case" -ForegroundColor Cyan
Write-Host 'Do not run more than one case server. Keep this window open.'
& conda run --no-capture-output -n gz-env gz.bat sim -s -v 4 "$world"
if($LASTEXITCODE -ne 0){throw "SERVER_EXIT $LASTEXITCODE"}
