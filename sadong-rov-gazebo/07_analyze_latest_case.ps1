param([ValidateSet('c00','c02','c05')][string]$Case='c00')
$ErrorActionPreference='Stop'
$root=$PSScriptRoot
$logs=Join-Path $root 'logs'
$log=Get-ChildItem -LiteralPath $logs -Filter "v061_${Case}_route_*.csv" -File | Sort-Object LastWriteTime -Descending | Select-Object -First 1
if(-not $log){throw "No log found for $Case in $logs"}
& conda run --no-capture-output -n gz-env python (Join-Path $root 'analyze_pid_csv_v060.py') "$($log.FullName)"
if($LASTEXITCODE -ne 0){throw "ANALYSIS_FAIL $LASTEXITCODE"}
