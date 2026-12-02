param([ValidateSet('c00','c02','c05')][string]$Case='c05')
$ErrorActionPreference='Stop'
& conda run --no-capture-output -n gz-env python (Join-Path $PSScriptRoot 'compare_ai_assist_v063.py') --case $Case
if($LASTEXITCODE -ne 0){ exit $LASTEXITCODE }
