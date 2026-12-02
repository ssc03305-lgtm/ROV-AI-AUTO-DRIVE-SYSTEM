$ErrorActionPreference='Stop'
$root=$PSScriptRoot
& conda run --no-capture-output -n gz-env python (Join-Path $root 'compare_current_v061.py')
if($LASTEXITCODE -ne 0){throw "COMPARE_FAIL $LASTEXITCODE"}
