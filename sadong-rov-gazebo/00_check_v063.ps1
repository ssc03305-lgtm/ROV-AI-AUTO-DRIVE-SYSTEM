$ErrorActionPreference='Stop'
& (Join-Path $PSScriptRoot '00_check_package.ps1')
if($LASTEXITCODE -ne 0){throw 'BASE_PACKAGE_CHECK_FAILED'}
& conda run --no-capture-output -n gz-env python (Join-Path $PSScriptRoot 'rov_ai_assist_waypoint_v063.py') --case c05 --mode assist --dry-run
if($LASTEXITCODE -ne 0){throw 'AI_PREFLIGHT_FAILED'}
Write-Host 'V063_PREFLIGHT_OK' -ForegroundColor Green
