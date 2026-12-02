$ErrorActionPreference='Stop'
& conda run --no-capture-output -n gz-env python (Join-Path $PSScriptRoot 'train_ai_shadow_v062.py')
if($LASTEXITCODE -ne 0){exit $LASTEXITCODE}
