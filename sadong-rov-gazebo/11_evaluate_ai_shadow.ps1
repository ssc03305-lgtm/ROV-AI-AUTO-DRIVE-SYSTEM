param([ValidateSet('c00','c02','c05')][string]$Case='c05')
$ErrorActionPreference='Stop'
& conda run --no-capture-output -n gz-env python (Join-Path $PSScriptRoot 'evaluate_ai_shadow_v062.py') --case "$Case"
if($LASTEXITCODE -ne 0){exit $LASTEXITCODE}
