$ErrorActionPreference='Stop'
$root=$PSScriptRoot
foreach($case in @('c00','c02','c05')){
  $world=Join-Path $root "worlds\v061_current_$case.sdf"
  if(-not(Test-Path -LiteralPath $world)){throw "MISSING WORLD: $world"}
  Write-Host "WORLD_OK: $case"
}
$obj=Join-Path $root 'models\sadong_seabed_collision\meshes\sadong_seabed_clean.obj'
if(-not(Test-Path -LiteralPath $obj)){throw "MISSING_MESH: $obj"}
& conda run --no-capture-output -n gz-env python (Join-Path $root 'rov_current_waypoint_v0613.py') --case c00 --dry-run
if($LASTEXITCODE -ne 0){throw 'PREFLIGHT_FAIL'}
Write-Host 'PACKAGE_CHECK_OK'
