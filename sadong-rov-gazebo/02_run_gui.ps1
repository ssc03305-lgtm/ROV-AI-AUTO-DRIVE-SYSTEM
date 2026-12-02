$ErrorActionPreference='Stop'
$root=$PSScriptRoot
$models=Join-Path $root 'models'
$env:GZ_SIM_RESOURCE_PATH=if($env:GZ_SIM_RESOURCE_PATH){"$models;$env:GZ_SIM_RESOURCE_PATH"}else{$models}
$gui=Join-Path $root 'gui\rov_waypoint_v060.config'
& conda run --no-capture-output -n gz-env gz.bat sim -g -v 4 --gui-config "$gui"
if($LASTEXITCODE -ne 0){throw "GUI_EXIT $LASTEXITCODE"}
