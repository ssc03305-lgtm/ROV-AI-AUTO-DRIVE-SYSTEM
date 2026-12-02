$ErrorActionPreference='Stop'
& conda run --no-capture-output -n gz-env python (Join-Path $PSScriptRoot 'camera_wasd_v054.py')
